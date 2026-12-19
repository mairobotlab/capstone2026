"""Bind baseline cached BREPs to the fixed master by exact re-import serialization.

Read-only for master, index and cache. Temporary regenerated BREPs are written
under /tmp. A byte mismatch is reported as unresolved, never a geometry pass.
"""
from pathlib import Path
import hashlib
import json
import shutil
import tempfile

from OCP.BRepTools import BRepTools
from step_io import read_parts

CAD = Path(__file__).resolve().parents[1]
OUT = CAD / 'prototypes/arrival-fit-candidate/baseline-cache-provenance.json'
BASE_SHA = 'a981a0133f095adbbbda7b63b49c813b758cbc05c84323756cb8e1839a5234f7'
INDEX_SHA = '0a4fa541e46027846d09c2a4c90ccb7bc0a37d77fa84ddc7f54ba20f41d7dcb2'


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    generator_sha = sha(Path(__file__))
    reader_path = CAD / 'source/step_io.py'
    reader_sha = sha(reader_path)
    master, index_path = CAD / 'MASCOT.step', CAD / 'model-index.json'
    master_before, index_before = sha(master), sha(index_path)
    assert master_before == BASE_SHA and index_before == INDEX_SHA
    index = json.loads(index_path.read_text())
    assert index['source_step_sha256'] == BASE_SHA and index['revision'] == 'R36J'
    expected = set(index['parts'])
    paths = {n: CAD / 'cache' / (n + '.brep') for n in expected}
    missing = sorted(n for n, p in paths.items() if not p.is_file())
    if missing:
        raise RuntimeError('Missing baseline cache files: ' + ', '.join(missing))
    before = {n: sha(p) for n, p in paths.items()}
    temporary = Path(tempfile.mkdtemp(prefix='mascot-baseline-cache-proof-', dir='/tmp'))
    print('Reading hash-bound master once:', len(expected), 'expected parts', flush=True)
    parts = read_parts(master)
    names = [q['name'] for q in parts]
    assert len(names) == len(set(names)) and set(names) == expected
    rows, mismatches = [], []
    for i, part in enumerate(parts, 1):
        name = part['name']
        assert part['valid'], name
        path = temporary / (name + '.brep')
        BRepTools.Write_s(part['shape'], str(path))
        assert path.is_file() and path.stat().st_size > 0
        imported_sha = sha(path)
        exact = imported_sha == before[name]
        row = {'name': name, 'master_import_brep_sha256': imported_sha,
               'cache_sha256_before': before[name], 'exact_serialized_bytes_match': exact,
               'master_import_valid': part['valid']}
        rows.append(row)
        if not exact:
            mismatches.append({'name': name, 'regenerated_brep': str(path),
                               'cache_file': str(paths[name]),
                               'status': 'BYTE_MISMATCH_GEOMETRY_UNRESOLVED',
                               'next_check': 'Inspect serialization difference; if structural difference cannot be ruled out, compare geometry with solid symmetric difference or surface-specific equivalence. Bounds/volume alone are insufficient.'})
        else:
            path.unlink()
        if i % 50 == 0 or i == len(parts):
            print('Serialized', i, '/', len(parts), 'mismatches', len(mismatches), flush=True)
    after = {n: sha(p) for n, p in paths.items()}
    unchanged = before == after
    assert sha(master) == master_before and sha(index_path) == index_before
    assert sha(Path(__file__)) == generator_sha and sha(reader_path) == reader_sha
    for row in rows:
        row['cache_sha256_after'] = after[row['name']]
    report = {'status': 'EXACT_MASTER_IMPORT_CACHE_MATCH' if unchanged and not mismatches else 'UNRESOLVED',
              'source_step_sha256': BASE_SHA, 'source_index_sha256': INDEX_SHA,
              'generator_sha256': generator_sha, 'step_reader_sha256': reader_sha,
              'method': 'One full STEPCAF read_parts import from the fixed master, preserving assembly placements; each leaf serialized by the same BRepTools.Write_s call used in unpack_step.py; compare exact SHA256 to existing cache bytes.',
              'parts_expected': len(expected), 'parts_imported': len(parts),
              'exact_match_count': sum(q['exact_serialized_bytes_match'] for q in rows),
              'byte_mismatch_count': len(mismatches), 'cache_unchanged_before_after': unchanged,
              'master_and_index_unchanged_before_after': True,
              'cache_sha256_before': before, 'cache_sha256_after': after,
              'parts': rows, 'mismatches': mismatches,
              'temporary_mismatch_directory': str(temporary) if mismatches else None,
              'production_files_modified': False, 'manufacturing_release': False,
              'scope': 'Cache provenance only. Exact byte equality binds each cached geometry and placement to this master import; it does not qualify physical fit, collisions, motion, manufacture or running behavior.'}
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(report, indent=2) + '\n')
    if not mismatches:
        shutil.rmtree(temporary)
    print(json.dumps({'report': str(OUT), 'exact_match_count': report['exact_match_count'],
                      'mismatches': len(mismatches), 'unchanged': unchanged}, indent=2), flush=True)
    assert unchanged and not mismatches, 'Cache equivalence unresolved; inspect proof report.'


if __name__ == '__main__':
    main()
