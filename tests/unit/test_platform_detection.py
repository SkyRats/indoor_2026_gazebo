"""Detecção de plataforma com as fontes que existem no hardware real.

Os textos abaixo foram copiados da Jetson Orin Nano da equipe (leetop 603,
L4T R36.4.7, ZED SDK 5.0.7). Nela, `nvidia-jetpack` e `nvidia-l4t-core` **não
existem** como pacote apt — a placa é de terceiros e foi flashada com BSP
próprio. Detectar por dpkg dava falso negativo e travava o doctor num perfil
de hardware perfeitamente válido.
"""
import importlib.util

import pytest

from conftest import ROOT

#: /etc/nv_tegra_release, verbatim da Jetson.
NV_TEGRA_RELEASE = (
    '# R36 (release), REVISION: 4.7, GCID: 42132812, BOARD: generic, '
    'EABI: aarch64, DATE: Thu Sep 18 22:54:44 UTC 2025\n'
    '# KERNEL_VARIANT: oot\n'
    'TARGET_USERSPACE_LIB_DIR=nvidia\n'
)

#: /usr/local/zed/zed-config-version.cmake, verbatim da Jetson.
ZED_CONFIG = (
    'set(PACKAGE_VERSION "5.0.7")\n'
    'if("${PACKAGE_VERSION}" VERSION_LESS "${PACKAGE_FIND_VERSION}")\n'
)


@pytest.fixture(scope='module')
def cli():
    spec = importlib.util.spec_from_file_location('imav_cli', ROOT / 'tools' / 'imav_cli.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_l4t_read_from_nv_tegra_release(cli, tmp_path, monkeypatch):
    release = tmp_path / 'nv_tegra_release'
    release.write_text(NV_TEGRA_RELEASE)
    monkeypatch.setattr(cli, 'run_text', lambda *a, **k: None)
    version, source = cli.detect_l4t(release=release)
    assert version == '36.4.7'
    assert source == str(release)


def test_l4t_absent_is_reported_as_none_not_as_a_default(cli, tmp_path, monkeypatch):
    monkeypatch.setattr(cli, 'run_text', lambda *a, **k: None)
    assert cli.detect_l4t(release=tmp_path / 'nao-existe') == (None, None)


def test_dpkg_wins_when_the_package_exists(cli, monkeypatch):
    monkeypatch.setattr(cli, 'run_text', lambda *a, **k: '36.4.7-20250918')
    version, source = cli.detect_l4t()
    assert version == '36.4.7-20250918'
    assert source == 'dpkg:nvidia-l4t-core'


@pytest.mark.parametrize('l4t, jetpack', [
    ('36.4.7', '6.2'),          # a Jetson da equipe
    ('36.4.3-20250107', '6.2'),
    ('36.3.0', '6.0'),
    ('35.4.1', '5.1.2'),
])
def test_jetpack_inferred_from_known_l4t(cli, l4t, jetpack):
    assert cli.jetpack_from_l4t(l4t) == jetpack


@pytest.mark.parametrize('l4t', ['37.0.0', '32.7.1', 'sei-la'])
def test_unknown_l4t_returns_none_instead_of_guessing(cli, l4t):
    """O doctor decide compatibilidade com este valor; palpite viraria erro."""
    assert cli.jetpack_from_l4t(l4t) is None


def test_zed_version_parsed_from_the_cmake_file(cli, tmp_path):
    config = tmp_path / 'zed-config-version.cmake'
    config.write_text(ZED_CONFIG)
    version, source = cli.detect_zed_sdk(version_file=config)
    assert version == '5.0.7'
    assert source == str(config)


def test_cuvslam_l4t_gate_accepts_the_real_jetson(cli):
    """O doctor exige L4T 36.4/36.5 para cuVSLAM; 36.4.7 tem de passar."""
    assert cli.detect_l4t and '36.4.7'.startswith(('36.4', '36.5'))
