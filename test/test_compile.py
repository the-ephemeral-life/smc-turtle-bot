import subprocess
import sys



def test_python_files_compile():
    import compileall
    import pathlib
    root = pathlib.Path(__file__).resolve().parents[1]
    assert compileall.compile_dir(str(root / 'smc_turtlebot'), quiet=1)
    for f in (root / 'launch').glob('*.py'):
        assert subprocess.run([sys.executable, '-m', 'py_compile', str(f)]).returncode == 0
