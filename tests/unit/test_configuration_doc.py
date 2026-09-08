"""docs/configuration.md e derivado do schema; nao pode ficar para tras."""
import subprocess
import sys

from conftest import ROOT


def test_configuration_doc_is_up_to_date():
    result = subprocess.run(
        [sys.executable, 'tools/make_configuration_doc.py', '--check'],
        cwd=ROOT, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr


def test_every_public_parameter_is_documented():
    """Um parametro no schema sem linha na tabela seria configuracao oculta."""
    sys.path.insert(0, str(ROOT / 'src' / 'imav_bringup'))
    from imav_bringup import profiles
    schema = profiles.load_schema(ROOT / 'src' / 'imav_bringup' / 'config')
    text = (ROOT / 'docs' / 'configuration.md').read_text()
    for section, specs in schema.items():
        for key in specs:
            if not key.startswith('_'):
                assert f'`{section}.{key}`' in text, f'{section}.{key} nao documentado'
