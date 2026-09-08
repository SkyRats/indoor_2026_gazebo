"""A documentação tem de apontar para coisas que existem.

Link quebrado em documentação é barato de criar e caro de descobrir: quem
segue o link é justamente quem não conhece o repositório.
"""
import re

import pytest

from conftest import ROOT

DOCS = sorted(set(list(ROOT.glob('*.md')) + list(ROOT.glob('docs/**/*.md'))
                  + list(ROOT.glob('vendor/*/UPSTREAM.md'))
                  + list(ROOT.glob('archive/**/*.md'))))
LINK = re.compile(r'\[([^\]]+)\]\(([^)#]+)(?:#[^)]*)?\)')


@pytest.mark.parametrize('path', DOCS, ids=lambda p: str(p.relative_to(ROOT)))
def test_internal_links_resolve(path):
    broken = [target for _, target in LINK.findall(path.read_text())
              if not target.startswith(('http://', 'https://', 'mailto:'))
              and not (path.parent / target).exists()]
    assert broken == [], broken


def test_the_documented_entry_points_exist():
    """O README promete três comandos; eles têm de estar no CLI."""
    cli = (ROOT / 'tools' / 'imav_cli.py').read_text()
    for command in ('doctor', 'build', 'sim', 'test', 'status', 'logs',
                    'console', 'down', 'bootstrap', 'shell', 'env'):
        assert f"sub.add_parser('{command}'" in cli, command


def test_old_operational_docs_are_archived_not_referenced():
    """O tutorial antigo não pode voltar a ser fonte: ele manda subir a ponte duas vezes."""
    for name in ('TUTORIAL_LAUNCH.md', 'HISTORICO_SESSAO.md'):
        assert not (ROOT / name).exists(), f'{name} voltou para a raiz'
        assert (ROOT / 'docs' / 'archive' / name).is_file()
    readme = (ROOT / 'README.md').read_text()
    assert 'TUTORIAL_LAUNCH' not in readme


def test_every_adr_is_linked_from_agents_or_readme():
    referenced = ((ROOT / 'AGENTS.md').read_text() + (ROOT / 'README.md').read_text()
                  + ' '.join(p.read_text() for p in (ROOT / 'docs').glob('*.md')))
    for adr in sorted((ROOT / 'docs' / 'adr').glob('*.md')):
        assert adr.name in referenced or 'docs/adr/' in referenced, adr.name
