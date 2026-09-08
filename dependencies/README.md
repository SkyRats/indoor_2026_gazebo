# Dependências externas

Os checkouts ficam em `${IMAV_DEPS_ROOT:-$HOME/imav2026_deps}` e nunca dentro
deste repositório. `imav.repos` é compatível com `vcs import`; `versions.yaml`
acrescenta finalidade e versões de sistema.

`./tools/imav bootstrap` cria somente diretórios core ausentes. Use
`./tools/imav bootstrap --with-vio` para incluir os repositórios VIO. Ele não move,
atualiza nem apaga um checkout existente. Caminhos locais ficam exclusivamente
em `config/local.env`.

Isaac ROS Visual SLAM está fixado na `release-3.2` para ROS 2 Humble e JetPack
6.1/6.2. O wrapper ZED está fixado em v5.2.2 para o baseline `GEN_3`. Esses
repositórios constam no manifesto, mas a instalação CUDA/NITROS e do ZED SDK
não é automatizada às cegas; siga [docs/setup.md](../docs/setup.md) e valide a
máquina com `./tools/imav doctor --profile <perfil>`.

RTAB-Map instalado pelo sistema é opcional para mapping ou benchmark legacy;
não é requisito da odometria primária.
