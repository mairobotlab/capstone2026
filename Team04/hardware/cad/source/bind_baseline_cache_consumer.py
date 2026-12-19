"""Bind the exact master/cache proof to the cache consumed by the frozen builder."""
from pathlib import Path
import hashlib
import json

CAD = Path(__file__).resolve().parents[1]
OUT = CAD / 'prototypes/arrival-fit-candidate'


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    own_sha = sha(Path(__file__))
    proof_path = OUT / 'baseline-cache-provenance.json'
    snapshot = OUT / 'baseline-cache-master-import-proof.json'
    if not snapshot.exists():
        snapshot.write_bytes(proof_path.read_bytes())
    original_sha = sha(snapshot)
    proof = json.loads(snapshot.read_text())
    assert proof['status'] == 'EXACT_MASTER_IMPORT_CACHE_MATCH'
    assert proof['byte_mismatch_count'] == 0 and proof['exact_match_count'] == 371
    assert proof['cache_unchanged_before_after']
    assert sha(CAD / 'source/verify_baseline_cache_provenance.py') == proof['generator_sha256']
    assert sha(CAD / 'source/step_io.py') == proof['step_reader_sha256']
    combined_path = OUT / 'combined-verification.json'
    combined_sha = sha(combined_path)
    combined = json.loads(combined_path.read_text())
    consumed = combined['baseline_cache_sha256']
    assert combined['baseline_step_sha256'] == proof['source_step_sha256']
    assert combined['pass_nominal_checks']
    assert consumed == proof['cache_sha256_before'] == proof['cache_sha256_after']
    current = {n: sha(CAD / 'cache' / (n + '.brep')) for n in consumed}
    assert current == consumed
    assert sha(combined_path) == combined_sha and sha(snapshot) == original_sha
    assert sha(Path(__file__)) == own_sha
    proof['consumer_binding'] = {
        'generator_sha256': own_sha,
        'original_master_import_proof': snapshot.name,
        'original_master_import_proof_sha256': original_sha,
        'combined_verification_file': combined_path.name,
        'combined_verification_sha256': combined_sha,
        'combined_generator_sha256': combined['generator_sha256'],
        'candidate_step_sha256': combined['candidate_step_sha256'],
        'compared_parts': len(consumed),
        'builder_consumed_map_equals_proof_before_and_after': True,
        'current_cache_map_equals_builder_consumed_map': True,
        'meaning': 'All 371 cached baseline BREPs consumed by the frozen candidate builder exactly match the full master decomposition; no collision or motion recomputation was performed here.'}
    proof_path.write_text(json.dumps(proof, indent=2) + '\n')
    print(json.dumps({'report': str(proof_path), 'sha256': sha(proof_path),
                      'compared_parts': len(consumed), 'exact_binding_pass': True}, indent=2))


if __name__ == '__main__':
    main()
