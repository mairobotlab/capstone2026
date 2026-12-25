"""CPU regressions without Qwen loading or network requests."""
from pathlib import Path
import os,shutil,subprocess,sys

root=Path(__file__).resolve().parent
env=dict(os.environ,BDS_TEST_CODE=str(root/'BDS_Lab_CInput_20261206'),PYTHONIOENCODING='utf-8')
subprocess.run([sys.executable,str(root/'check_install.py')],check=True,env=env)
subprocess.run([sys.executable,'-m','unittest','discover','-s','tests'],cwd=root/'bds_platform',env=env,check=True)
if shutil.which('node'):
 for args in (['--check','static/app.js'],['tests/test_b07_ui.cjs'],['tests/test_sequence_ui.cjs']):
  subprocess.run(['node',*args],cwd=root/'bds_platform',env=env,check=True)
else:print('Node.js not installed: JS tests skipped (server execution does not require Node.js).')
