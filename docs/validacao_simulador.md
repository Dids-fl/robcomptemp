# Validação no simulador

Este documento reúne as rodadas das missões no simulador Gazebo feitas em 25/11/2026, todas no sentido usado até então (entrada pela porta do ramo direito da pista e saída pela do ramo esquerdo). **Em 03/12/2026 o projeto passou a seguir a convenção do professor (entrada A0, oeste; saída D0, leste), o inverso desse sentido. As rodadas abaixo são da versão anterior e precisam ser refeitas com a convenção nova.** Os dados foram extraídos dos logs de cada execução (`~/.ros/log/python3_*.log` e logs dos testes automáticos). Nenhuma missão foi executada no robô real até esta data.

## Como reproduzir

```bash
cd ~/colcon_ws && colcon build --symlink-install --packages-select robcomp_projeto && source install/setup.bash
ros2 launch robcomp_projeto teste.launch.py numero:=5                 # pista 26B
ros2 launch robcomp_projeto teste.launch.py numero:=3 trecho:=volta
ros2 launch robcomp_projeto teste.launch.py numero:=7 labirinto:=lab  # labirinto com as medidas do laboratório
```

Rode as missões 5 e 6 antes das 1, 2 e 4: elas gravam a posição da saída e do creeper usada pelo labirinto conhecido.

## Cenários

| Cenário | Mundo | Posição inicial do robô |
|---|---|---|
| Pista 26B | `pista26B.world` (da disciplina) | conforme a missão: região inicial, entrada, saída ou dentro do labirinto |
| Pista com tag | `teste_tag.world` (pista 26B + um totem com a AprilTag 100 num beco do labirinto) | missões 7 e 9 |
| Laboratório | `lab_real.world` (paredes com as medidas do `map.pgm` da APS 8, sem linha) | porta A, virado para dentro |

O robô simulado não tem garra móvel. A captura é simulada pelo nó `garra_simulada`, que retira o creeper do mundo quando a garra fecha com ele a até 30 cm à frente; na missão 8 o creeper é retirado no início, como se já estivesse na garra. As coordenadas abaixo são do frame `map` do Cartographer, que começa na posição inicial do robô.

## Critérios de sucesso

- 1, 2 e 5: chegar à porta B (saída); na 2, fechar a garra com o creeper à frente.
- 3 (ida): terminar dentro do labirinto, logo após a porta A.
- 3 (volta), 4, 8 e 9: terminar na região inicial ("Dentro da regiao inicial" ou chegada pelo mapa após o fim da linha).
- 6: fechar a garra com o creeper à frente.
- 7 e 9: registrar a tag 100 a menos de 0,35 m da posição real (pista: (0,20; -1,95) na 7 e (3,50; -1,85) na 9; laboratório: (0,19; -1,18)).
- "MISSAO CONCLUIDA" sozinho não é considerado sucesso.

## Versões do código

| Período (25/11) | Versão | Diferença para o código atual |
|---|---|---|
| até 17h28 | em desenvolvimento | missão 8 ainda sem fechar a garra no início; raio de chegada 0,20 m; sem alcance de 0,9 m da busca visual |
| 17h28 a 17h38 | em desenvolvimento | raio de chegada à região ainda 0,20 m |
| 17h45 a 20h50 | `aba1dda` e `b6dfdfe` (mesma lógica) | só a escolha da AprilTag (missões 7 e 9) |
| a partir de 20h55 | `987f900` (atual) | — |

`b6dfdfe` só renomeou variáveis e organizou o código; a equivalência com `aba1dda` foi verificada função por função. Uma rodada é contada como **código atual** quando a lógica usada por aquela missão já era a de hoje.

## Resumo com o código atual

| Missão | Rodadas | Sucessos | Tempo (s) | Cenários |
|---|---|---|---|---|
| 1 - Atravessar | 4 | 4 | 90, 96, 98, 139 | pista26B |
| 2 - Buscar o creeper | 2 | 2 | 104, 106 | pista26B |
| 3 - Linha (ida) | 2 | 2 | 33, 33 | pista26B |
| 3 - Linha (volta) | 2 | 2 | 47, 47 | pista26B |
| 4 - Expedição conhecida | 1 | 1 | 199 | pista26B |
| 5 - Explorar e achar a saída | 2 | 2 | 124, 129 | pista26B |
| 6 - Encontrar o creeper | 2 | 2 | 75, 101 | lab_real |
| 7 - Encontrar o AprilTag | 1 | 1 | 259 | teste_tag |
| 8 - Resgatar e retornar | 2 | 1 | 134 | pista26B |
| 9 - Expedição completa | 0 | — | — | — |

Observações:
- Missão 7: com o código atual houve 1 rodada (sucesso, tag lida a 0,64 m). Antes da correção de `987f900`, 6 de 10 rodadas registraram a tag certa (tabela abaixo); as erradas registraram a tag do próprio creeper (11) ou o totem com a tag 100 do lado de fora da casa.
- Missão 8: 1 sucesso e 1 falha com o código atual. Na falha, o robô começou dentro do labirinto sem mapa, reconheceu a porta A (de entrada) como saída e não chegou à região inicial. É uma limitação conhecida: sem mapa prévio, o robô não distingue as duas portas.
- Missão 9: nenhuma rodada completa com o código atual. A única iniciada (20h37, antes da correção da tag) registrou a tag certa e pegou o creeper, mas foi interrompida pelo encerramento do teste.

## Todas as rodadas

| Hora | Missão | Cenário | Início | Código atual? | Tempo (s) | Resultado | Executada por |
|---|---|---|---|---|---|---|---|
| 16:41 | 1 - Atravessar | pista26B | entrada | sim | 139 | sucesso | aluno |
| 16:44 | 2 - Buscar o creeper | pista26B | entrada | não | 103 | sucesso | aluno |
| 16:46 | 3 - Linha (ida) | pista26B | regiao | sim | 33 | sucesso | aluno |
| 16:47 | 4 - Expedição conhecida | pista26B | regiao | não | 201 | sucesso | aluno |
| 16:51 | 5 - Explorar e achar a saída | pista26B | entrada | sim | 124 | sucesso | aluno |
| 16:54 | 6 - Encontrar o creeper | pista26B | entrada | não | 205 | sucesso | aluno |
| 17:21 | 7 - Encontrar o AprilTag | teste_tag | entrada | não | 191 | tag ERRADA (100 a 1.9 m da escondida) | aluno |
| 17:25 | 8 - Resgatar e retornar | pista26B | dentro | não | 69 | interrompida pelo aluno (Ctrl+C) | aluno |
| 17:26 | 8 - Resgatar e retornar | pista26B | dentro | não | 45 | interrompida pelo aluno (Ctrl+C) | aluno |
| 17:31 | 8 - Resgatar e retornar | pista26B | dentro | não | 169 | concluída: a linha acabou antes da região e o robô completou a chegada pelo mapa | aluno |
| 17:35 | 8 - Resgatar e retornar | pista26B | dentro | não | 169 | concluída: a linha acabou antes da região e o robô completou a chegada pelo mapa | aluno |
| 17:41 | 8 - Resgatar e retornar | pista26B | dentro | sim | 134 | sucesso | aluno |
| 17:46 | 7 - Encontrar o AprilTag | teste_tag | entrada | não | 164 | sucesso: tag 100 a 0.04 m da posição real | aluno |
| 17:50 | 7 - Encontrar o AprilTag | teste_tag | entrada | não | 364 | sucesso: tag 100 a 0.14 m da posição real | aluno |
| 17:57 | 7 - Encontrar o AprilTag | lab_real | lab_cima | não | 84 | sucesso: tag 100 a 0.13 m da posição real | aluno |
| 17:59 | 9 - Expedição completa | teste_tag | regiao | não | 441 | sucesso: tag 100 a 0.10 m da posição real | aluno |
| 17:59 | 7 - Encontrar o AprilTag | teste_tag | entrada | não | 307 | sucesso: tag 100 a 0.10 m da posição real | aluno |
| 18:06 | 1 - Atravessar | pista26B | entrada | sim | 90 | sucesso | aluno |
| 18:07 | 6 - Encontrar o creeper | lab_real | lab_cima | sim | 75 | sucesso | aluno |
| 18:33 | 9 - Expedição completa | teste_tag | regiao | não | 396 | tag ERRADA (100 a 1.9 m da escondida) | aluno |
| 20:12 | 3 - Linha (ida) | pista26B | regiao | sim | 33 | sucesso | teste automático |
| 20:13 | 1 - Atravessar | pista26B | entrada | sim | 96 | sucesso | aluno |
| 20:13 | 3 - Linha (volta) | pista26B | saida | sim | 47 | sucesso | teste automático |
| 20:14 | 1 - Atravessar | pista26B | entrada | sim | 98 | sucesso | teste automático |
| 20:15 | 2 - Buscar o creeper | pista26B | entrada | sim | 106 | sucesso | aluno |
| 20:17 | 2 - Buscar o creeper | pista26B | entrada | sim | 104 | sucesso | teste automático |
| 20:17 | 7 - Encontrar o AprilTag | teste_tag | entrada | não | 214 | sucesso: tag 100 a 0.06 m da posição real | aluno |
| 20:19 | 5 - Explorar e achar a saída | pista26B | entrada | sim | 129 | sucesso | teste automático |
| 20:21 | 6 - Encontrar o creeper | lab_real | lab_cima | sim | 101 | sucesso | teste automático |
| 20:24 | 7 - Encontrar o AprilTag | teste_tag | entrada | não | 183 | tag ERRADA (11 a 3.7 m da escondida) | teste automático |
| 20:27 | 8 - Resgatar e retornar | pista26B | dentro | sim | 359 | FALHA: saiu pela porta de entrada e não chegou à região em 360 s | teste automático |
| 20:28 | 7 - Encontrar o AprilTag | teste_tag | entrada | não | 242 | tag ERRADA (100 a 1.9 m da escondida) | teste automático |
| 20:33 | 7 - Encontrar o AprilTag | teste_tag | entrada | não | 265 | tag ERRADA (100 a 1.9 m da escondida) | teste automático |
| 20:34 | 4 - Expedição conhecida | pista26B | regiao | sim | 199 | sucesso | teste automático |
| 20:37 | 9 - Expedição completa | teste_tag | regiao | não | 331 | interrompida (teste encerrado manualmente) | teste automático |
| 20:38 | 7 - Encontrar o AprilTag | teste_tag | entrada | não | 316 | sucesso: tag 100 a 0.15 m da posição real | teste automático |
| 20:58 | 7 - Encontrar o AprilTag | teste_tag | entrada | sim | 259 | sucesso: tag 100 a 0.09 m da posição real | aluno |
| 21:07 | 8 - Resgatar e retornar | pista26B | dentro | sim | 66 | interrompida (teste encerrado manualmente) | teste automático |
| 21:07 | 3 - Linha (volta) | pista26B | saida | sim | 47 | sucesso | teste automático |

## Trechos de log (uma rodada com o código atual por missão)

**1 - Atravessar** (pista26B, 20:14):

```
[   0.0 s] [missao] === etapa 1/2: entrada
[   0.3 s] [missao] === etapa 2/2: ir_saida
[  61.5 s] [explorador] CREEPER green em (3.58, -2.61)
[  98.4 s] [missao] MISSAO CONCLUIDA
```

**2 - Buscar o creeper** (pista26B, 20:17):

```
[   0.0 s] [missao] === etapa 1/4: entrada
[   0.3 s] [missao] === etapa 2/4: ir_creeper
[  41.5 s] [explorador] CREEPER green em (3.70, -2.62)
[  48.9 s] [missao] === etapa 3/4: pegar
[  54.1 s] [pega_creeper] garra: abrir
[  62.3 s] [pega_creeper] garra: fechar
[  64.4 s] [pega_creeper] garra: cima
[  66.6 s] [missao] === etapa 4/4: ir_saida
[ 103.6 s] [missao] MISSAO CONCLUIDA
```

**3 - Linha (ida)** (pista26B, 20:12):

```
[   0.0 s] [missao] === etapa 1/1: linha_ida
[  21.8 s] [segue_linha] seguir -> entrar
[  32.7 s] [missao] MISSAO CONCLUIDA
```

**3 - Linha (volta)** (pista26B, 21:07):

```
[   0.0 s] [missao] === etapa 1/1: linha_volta
[  47.0 s] [segue_linha] Dentro da regiao inicial.
[  47.2 s] [missao] MISSAO CONCLUIDA
```

**4 - Expedição conhecida** (pista26B, 20:34):

```
[   0.0 s] [missao] === etapa 1/7: linha_ida
[  21.7 s] [segue_linha] seguir -> entrar
[  32.6 s] [missao] === etapa 2/7: entrada
[  33.8 s] [missao] === etapa 3/7: ir_creeper
[  76.6 s] [explorador] CREEPER green em (7.06, -2.54)
[  84.1 s] [missao] === etapa 4/7: pegar
[  90.5 s] [pega_creeper] garra: abrir
[  98.7 s] [pega_creeper] garra: fechar
[ 100.8 s] [pega_creeper] garra: cima
[ 103.0 s] [missao] === etapa 5/7: ir_saida
[ 137.8 s] [missao] === etapa 6/7: linha_volta
[ 188.0 s] [segue_linha] Dentro da regiao inicial.
[ 188.1 s] [missao] === etapa 7/7: entregar
[ 190.3 s] [entrega_creeper] garra: abrir
[ 195.1 s] [entrega_creeper] garra: fechar
[ 199.3 s] [missao] MISSAO CONCLUIDA
```

**5 - Explorar e achar a saída** (pista26B, 20:19):

```
[   0.0 s] [missao] === etapa 1/2: entrada
[   0.3 s] [missao] === etapa 2/2: explorar_saida
[  74.1 s] [explorador] CREEPER green em (3.73, -2.63)
[ 127.8 s] [explorador] SAIDA encontrada em (-0.04, -2.92)
[ 127.9 s] [missao] Indo para a saida.
[ 129.3 s] [missao] SAIDA ALCANCADA
[ 129.3 s] [missao] MISSAO CONCLUIDA
```

**6 - Encontrar o creeper** (lab_real, 20:21):

```
[   0.0 s] [missao] === etapa 1/3: entrada
[   0.3 s] [missao] === etapa 2/3: explorar_creeper
[  75.1 s] [explorador] CREEPER green em (1.48, -0.26)
[  81.0 s] [missao] === etapa 3/3: pegar
[  88.1 s] [pega_creeper] garra: abrir
[  96.3 s] [pega_creeper] garra: fechar
[  98.4 s] [pega_creeper] garra: cima
[ 100.6 s] [missao] MISSAO CONCLUIDA
```

**7 - Encontrar o AprilTag** (teste_tag, 20:58):

```
[   0.0 s] [missao] === etapa 1/2: entrada
[   0.3 s] [missao] === etapa 2/2: explorar_tag
[ 140.7 s] [explorador] CREEPER green em (3.69, -2.63)
[ 258.7 s] [explorador] APRILTAG 100 em (0.19, -1.86), lida a 0.64 m
[ 258.8 s] [missao] MISSAO CONCLUIDA
```

**8 - Resgatar e retornar** (pista26B, 17:41):

```
[   0.0 s] [missao] === etapa 1/4: dentro
[   0.1 s] [entrega_creeper] garra: fechar
[   2.1 s] [entrega_creeper] garra: cima
[   4.1 s] [missao] === etapa 2/4: explorar_saida
[  73.5 s] [explorador] SAIDA encontrada em (3.01, 0.97)
[  73.6 s] [missao] Indo para a saida.
[  75.5 s] [missao] SAIDA ALCANCADA
[  75.5 s] [missao] === etapa 3/4: linha_volta
[ 122.6 s] [segue_linha] Dentro da regiao inicial.
[ 122.8 s] [missao] === etapa 4/4: entregar
[ 124.9 s] [entrega_creeper] garra: abrir
[ 129.7 s] [entrega_creeper] garra: fechar
[ 133.8 s] [missao] MISSAO CONCLUIDA
```

