"""Portable seed-dataset utilities. Standard library only; never resplit on review import."""
from pathlib import Path, PurePosixPath
from collections import Counter, defaultdict
import argparse
import copy
import hashlib
import json
import zipfile


def read_jsonl(path):
    return [json.loads(s) for s in Path(path).read_text(encoding='utf-8-sig').splitlines() if s.strip()]


def write_jsonl(path, rows):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(''.join(json.dumps(r, ensure_ascii=False, allow_nan=False) + '\n' for r in rows), encoding='utf-8')


def write_json(path, obj):
    Path(path).write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')


def sha256(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for chunk in iter(lambda: f.read(4 * 1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def safe_path(root, rel):
    p = PurePosixPath(rel)
    if p.is_absolute() or '..' in p.parts or '\\' in rel or ':' in rel:
        raise ValueError('Unsafe relative path: ' + rel)
    dest = (Path(root) / rel).resolve()
    if not dest.is_relative_to(Path(root).resolve()):
        raise ValueError('Path outside dataset')
    return dest


def extract_bundle(archive, destination):
    destination = Path(destination)
    if destination.exists() and any(destination.iterdir()):
        raise ValueError('Use a new empty extraction directory; no overwrites')
    with zipfile.ZipFile(archive) as z:
        seen = set()
        for member in z.infolist():
            safe_path(destination, member.filename)
            if member.filename.casefold() in seen or (member.external_attr >> 16) & 0o170000 == 0o120000:
                raise ValueError('Duplicate path or symlink in ZIP')
            seen.add(member.filename.casefold())
        destination.mkdir(parents=True, exist_ok=True)
        z.extractall(destination)
    return destination


def blank_b07_observation():
    return {
        'pivot_foot_rubber_contact': 'unknown',
        'frame_index': None,
        'timestamp_s': None,
        'evidence_quality': 'not_computed',
        'method': None,
        'confidence': None,
    }


def export_row(row):
    """Ground truth stays separate from model input. No human notes/title/audio in input."""
    return {
        'id': row['id'], 'split': row['split'], 'group_id': row['group_id'],
        'model_input': {
            'visual': copy.deepcopy(row['visual']),
            'observations_status': 'pending_cv_extraction',
            'b07_observation': blank_b07_observation(),
            'runner_context': {'state': 'unknown', 'source': 'not_computed'},
            'audio_enabled': False,
        },
        'target': {'balk': row['binary_target'] == 'BALK'},
        'supervision': {
            'label_source': row['label_source'],
            'human_confirmed': row['human_confirmed'],
            'label_scope': row['label_scope'],
            'clause_ids_metadata_only': row['clause_ids'],
            'clauses_exhaustively_annotated': False,
            'clause_loss_enabled': False,
            'reason_loss_enabled': False,
            'source_action': row.get('source_action'),
        },
        'annotation_unit': 'whole_sequence_or_video',
        'positive_label_must_not_be_copied_to_every_window': True,
    }


def apply_normal_reviews(rows, reviews):
    updated = copy.deepcopy(rows)
    byid = {r['id']: r for r in updated}
    seen = set()
    for review in reviews:
        sid = review['id']
        if sid in seen:
            raise ValueError('Duplicate imported review: ' + sid)
        seen.add(sid)
        if sid not in byid or byid[sid]['domain'] != 'MLB_NORMAL_CANDIDATE':
            raise ValueError('Not a normal-candidate ID in this bundle: ' + sid)
        row = byid[sid]
        if review.get('source_sha256') != row['source_sha256']:
            raise ValueError('Video hash mismatch: ' + sid)
        # Re-import is a replacement: a correction to HOLD removes an old target.
        row.update(binary_target=None, human_confirmed=False, supervised_eligible=False,
                   label_status='pending_human_review', label_source='official_event_candidate',
                   clause_ids=[], label_scope='unverified_normal_candidate')
        row['imported_review'] = review
        if review.get('status') != 'approved':
            row['label_status'] = 'hold' if review.get('status') == 'hold' else 'pending_human_review'
            continue
        if not (review.get('evidence_reviewed') is True and review.get('rule_scope_checked') is True):
            raise ValueError('Approval missing direct review checkboxes: ' + sid)
        label = review.get('binary_label')
        if label not in {'NOT_BALK', 'NON_BALK'}:
            # A discovered balk needs separate target-clause review. Never coerce it to normal.
            row['label_status'] = 'requires_target_clause_review'
            continue
        row.update(binary_target='NOT_BALK', human_confirmed=True, supervised_eligible=True,
                   label_status='human_approved', label_source='human_video_review',
                   label_scope='reviewed_normal_video')
    return updated


def verify_rows(rows):
    ids = [r['id'] for r in rows]
    assert len(ids) == len(set(ids)), 'Duplicate sample IDs'
    groups, hashes = defaultdict(set), defaultdict(set)
    for r in rows:
        assert r['split'] in {'train', 'val', 'test_reserved'}
        groups[r['group_id']].add(r['split'])
        if r.get('source_sha256'):
            hashes[r['source_sha256']].add(r['split'])
        if r['domain'] == 'MLB_NORMAL_CANDIDATE' and not r['human_confirmed']:
            assert r['binary_target'] is None and not r['supervised_eligible']
        if r['domain'] == 'AIHUB_STAGED':
            assert r['source_fps'] is None and r['clause_ids'] == []
    assert all(len(v) == 1 for v in groups.values()), 'Group leakage across splits'
    assert all(len(v) == 1 for v in hashes.values()), 'Video duplicate leakage across splits'


def regenerate(root, review_file=None, output=None):
    root = Path(root)
    rows = read_jsonl(root / 'manifest.jsonl')
    if review_file:
        rows = apply_normal_reviews(rows, read_jsonl(review_file))
    verify_rows(rows)
    output = Path(output) if output else root / 'exports'
    output.mkdir(parents=True, exist_ok=True)
    write_jsonl(output / 'effective_manifest.jsonl', rows)
    counts = {}
    for split in ('train', 'val', 'test_reserved'):
        selected = [r for r in rows if r['split'] == split and r['supervised_eligible']]
        write_jsonl(output / (split + '.jsonl'), [export_row(r) for r in selected])
        write_jsonl(output / (split + '_human_only.jsonl'), [export_row(r) for r in selected if r['human_confirmed']])
        pending = [r for r in rows if r['split'] == split and not r['supervised_eligible']]
        write_jsonl(output / (split + '_pending_review.jsonl'), pending)
        counts[split] = {
            'usable': len(selected), 'pending_review': len(pending),
            'labels': dict(Counter(r['binary_target'] for r in selected)),
            'domains': dict(Counter(r['domain'] for r in selected)),
            'human_confirmed': sum(r['human_confirmed'] for r in selected),
        }
    stats = {'counts': counts, 'normal_reviews_imported': bool(review_file),
             'raw_visual_dataset_not_cv_packets': True,
             'source_labelled_studio_included': True,
             'automatic_normal_confirmation': False,
             'test_independence_not_verified': True,
             'test_metrics_require_reviewed_normal_and_positive_examples': True}
    write_json(output / 'export_report.json', stats)
    return stats


def verify_assets(root):
    root = Path(root)
    expected = json.loads((root / 'checksums.json').read_text(encoding='utf-8'))
    for rel, wanted in expected.items():
        actual = sha256(safe_path(root, rel))
        if actual != wanted:
            raise ValueError('Checksum mismatch: ' + rel)
    return {'verified_files': len(expected)}


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', default=str(Path(__file__).parent))
    ap.add_argument('--reviews')
    ap.add_argument('--output')
    ap.add_argument('--verify', action='store_true')
    args = ap.parse_args()
    if args.verify:
        print(json.dumps(verify_assets(args.root), ensure_ascii=False))
    print(json.dumps(regenerate(args.root, args.reviews, args.output), ensure_ascii=False, indent=2))
