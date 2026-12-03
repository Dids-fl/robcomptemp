# Projeto - Missões de Navegação e Resgate

## Integrantes do grupo

**Nome 1:** ___ (email: ___)

**Nome 2:** ___ (email: ___)

**Nome 3:** ___ (email: ___)

**Nome 4:** ___ (email: ___)

Relatório técnico: [relatorio.md](relatorio.md)

## Vídeos

| Missão | Link |
|---|---|
| 1 - Atravessar o labirinto | ___ |
| 2 - Buscar o creeper | ___ |
| 3 - Seguir as linhas (ida) | ___ |
| 3 - Seguir as linhas (volta) | ___ |
| 4 - Expedição conhecida (contínuo) | ___ |
| 5 - Explorar e encontrar a saída | ___ |
| 6 - Encontrar o creeper | ___ |
| 7 - Encontrar o AprilTag | ___ |
| 8 - Resgatar e retornar | ___ |
| 9 - Expedição completa (contínuo) | ___ |

## Como executar

```bash
cd ~/colcon_ws && colcon build --symlink-install --packages-select robcomp_projeto
source install/setup.bash
```

### Robô real

Com o bringup do robô, a câmera, o AprilTag e a garra ligados:

```bash
ros2 launch robcomp_projeto missao.launch.py numero:=5 ambiente:=real
```

| Missão | Comando (`ros2 launch robcomp_projeto missao.launch.py ambiente:=real ...`) | Onde o robô começa |
|---|---|---|
| 1 | `numero:=1` | na entrada, virado para dentro |
| 2 | `numero:=2` | na entrada, virado para dentro |
| 3 ida | `numero:=3` | na região inicial |
| 3 volta | `numero:=3 trecho:=volta` | na saída, virado para fora e alinhado com as paredes |
| 4 | `numero:=4` | na região inicial |
| 5, 6, 7 | `numero:=5`, `6` ou `7` | na entrada, virado para dentro |
| 8 | `numero:=8` | dentro do labirinto, na sala leste (C1), virado para o norte, com o creeper na garra levantada |
| 9 | `numero:=9` | na região inicial |

O launch inicia o Cartographer (mapa vazio), o RViz e o nó da missão.
A região inicial é a bifurcação do alto da pista. Seguimos a convenção do professor
(`casa26B/model.sdf`): a entrada é a porta A0, no lado oeste do labirinto, e a saída é a
porta D0, no lado leste. Na região inicial, coloque o robô sobre a linha, virado para o oeste
(para a linha de ida). Na ida ele pega o ramo da direita na bifurcação e depois segue
reto, atravessando o cruzamento em "+"; na volta ele sobe pela linha do lado da saída.
Na região inicial, coloque-o virado para a linha de ida.

Se você já rodou uma versão anterior (com entrada e saída invertidas), apague
`~/resultados_projeto/labirinto_conhecido.yaml` e `~/resultados_sim/labirinto_conhecido.yaml`.

Os pontos achados ficam em `~/resultados_projeto/`. As missões 5 e 6 gravam ali
`labirinto_conhecido.yaml` (creeper e saída em relação à entrada), que só as
missões 1, 2 e 4 leem. As missões 4 e 9 gravam nele a posição da região inicial vista da
saída, usada na 8 e na 3 volta. Apague esse arquivo se o labirinto mudar.

### Simulação

Um comando por missão: abre o Gazebo, a garra simulada, o Cartographer, o RViz e a missão,
com o robô já na posição inicial. A missão começa 12 s depois. Encerre com Ctrl+C antes da próxima.

```bash
ros2 launch robcomp_projeto teste.launch.py numero:=5
ros2 launch robcomp_projeto teste.launch.py numero:=3 trecho:=volta
ros2 launch robcomp_projeto teste.launch.py numero:=9b              # creeper em outro lugar
ros2 launch robcomp_projeto teste.launch.py numero:=5 labirinto:=lab  # medidas do laboratório (1, 2, 5, 6 e 7)
```

O robô simulado não tem garra móvel: `garra_simulada` remove o creeper do mundo quando a garra
fecha com ele à frente. Os resultados da simulação ficam em `~/resultados_sim/` e
`~/resultados_sim_lab/`, separados dos do robô real. O labirinto com as medidas do laboratório
é gerado por `robcomp_projeto/ferramentas/gera_mundo_lab.py` a partir do `map.pgm` da APS 8.

### Calibração

Os itens marcados com `(R)` em `robcomp_projeto/config/real.yaml` dependem do robô.
Com `--symlink-install`, editar o YAML já vale na próxima execução.

Câmera: `python3 robcomp_projeto/ferramentas/testa_camera.py` abre uma janela para cada
tópico de imagem publicado (cru e comprimido), com os quadros por segundo.

Cores (robô parado): `python3 robcomp_projeto/ferramentas/calibra_hsv.py`, na raiz do
repositório. A janela `mascaras` mostra o que o `real.yaml` enxerga como linha (amarelo) e
como creeper vermelho, verde e azul; clicar na janela `camera` imprime o HSV do ponto.
Ajuste `linha.hsv_min/hsv_max` e `creeper.faixas` até a linha e os creepers aparecerem
inteiros, sem pegar o chão. Teclas: 1 só linha, 2 só creepers, 0 tudo, q sai.
