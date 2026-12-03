# Relatório técnico

## 1. Visão geral

O pacote `robcomp_projeto` executa cada missão como uma lista de etapas. A classe `Missao` (`missao.py`) percorre essa lista e, em cada etapa, inicia uma ação e espera que ela chegue a `done`, no mesmo esquema de cliente e ação do módulo 3. Todos os nós rodam em um único processo, com um executor de uma thread. O Cartographer roda separado.

```mermaid
flowchart LR
  subgraph processo da missao
    M[Missao<br>lista de etapas] --> L[SegueLinha]
    M --> X[Explorador]
    M --> N[Navegador]
    M --> G[PegaCreeper / EntregaCreeper]
    X --> N
    P[Percepcao<br>laser, odom, camera, tags, TF, mapa] --> M
    P --> L & X & N & G
  end
  C[Cartographer] -- /map e TF map→odom --> P
  L & X & N & G -- /cmd_vel --> R[Robô]
```

`Percepcao` é o único nó que assina os sensores. As ações leem dele, o que evita processar a mesma imagem várias vezes. Cada ação tem um timer que só existe enquanto ela está ativa; por isso, em operação normal, apenas a ação ativa comanda `/cmd_vel`. Se o laser ou a odometria ficam mais de um segundo sem atualizar, a ação publica velocidade zero (cuidado trazido do GoTo da APS 8). Quando o `Explorador` usa o `Navegador`, quem publica é o `Navegador`.

As etapas de cada missão estão no dicionário `MISSOES`. A missão 9, por exemplo, é: linha de ida, entrada, explorar até achar o creeper, pegar, explorar até achar a tag (se ainda não foi vista), explorar até a saída, linha de volta e entregar. O creeper, a tag e a saída são observados durante todo o tempo no labirinto, em qualquer etapa, então a ordem em que aparecem não importa. Uma etapa que falha é repetida; na terceira falha a missão para.

## 2. Metodologia

### 2.1 Segue-linha

A câmera é segmentada em HSV e cada traço amarelo vira um centroide. O controle é proporcional ao erro horizontal normalizado (APS 7). Nos vãos do tracejado o robô continua por um tempo curto com parte do último giro. Se a linha some de vez, ele gira para o lado em que ela foi vista. Sem imagem recente da câmera, fica parado.

Em um cruzamento há vários traços, e a regra de escolha depende do trecho. Na ida o robô fica com o traço mais à direita entre os próximos, o que o leva da região inicial para o ramo da entrada (a porta A0, no lado oeste do labirinto, como definido pelo professor). Depois de 1,5 m ele passa a seguir reto, como na volta, para atravessar o cruzamento em "+" que existe no caminho sem virar para o ramo lateral. Na volta ele segue reto: escolhe o traço mais próximo do anterior, ignora os que estão a mais de 30% da largura da imagem dele e prefere os de baixo, mais perto do robô. Assim um traço distante de outra linha não o desvia.

A ida termina dentro do labirinto. O laser procura uma porta: um batente de cada lado, vão livre de 0,35 a 0,95 m e parede encostada em um dos batentes, para não confundir com dois postes. O meio da porta e a direção das paredes são gravados na odometria, e o robô segue a reta que passa por esse ponto até 0,25 m depois dela.

A volta termina quando o robô está a menos de 0,35 m da região inicial no mapa. Nas missões 4 e 9 essa posição é a da largada. Na missão 8 e na volta isolada da missão 3, que começam em outro lugar, ela é calculada a partir da saída com uma medida da pista, gravada pelas missões 4 e 9 ou escrita em `real.yaml`. Se a linha acabar antes, o robô avança o trecho que a câmera não enxerga e completa a chegada pelo mapa.

### 2.2 Localização e mapa

O Cartographer constrói o mapa e publica a transformação `map → odom`. A pose vem da TF `map → base_footprint`. O mapa começa vazio em toda execução, inclusive nas missões 1, 2 e 4.

A configuração `cartographer_labirinto.lua` restringe o fechamento de laço. Com a configuração padrão, que procura correspondências em uma janela de 7 m, o Cartographer casou trechos parecidos do labirinto na simulação e deformou o mapa. A janela foi reduzida para 0,6 m e o escore mínimo aumentado.

Na grade, uma célula com ocupação até 45 é livre, a partir de 60 é parede e as demais são tratadas como desconhecidas (`Mapa`, em `planejador.py`).

### 2.3 Planejamento: A\*, Dijkstra e campo de custo

*Campo de custo.* Uma transformada de distância dá, para cada célula, a distância à parede mais próxima. Abaixo do raio do robô a célula é proibida. Entre esse raio e um raio maior (0,30 m no robô real) o custo cresce de forma quadrática, o que leva o caminho para o meio do corredor.

*A\**. Para ir a um ponto, o A\* expande primeiro as células com menor soma de custo percorrido e distância em linha reta até o destino. Foi escolhido por encontrar o caminho de menor custo sem visitar o mapa todo e por ser simples de explicar. Os movimentos são em 8 direções. O caminho é recalculado a cada segundo, então obstáculos novos e trechos recém-mapeados entram no plano.

*Dijkstra*. É a mesma busca sem destino. Com uma única execução obtém-se o custo até todas as células alcançáveis, usado para comparar os candidatos da exploração.

*Seguidor.* O `Navegador` estende o GoTo: mira um ponto do caminho um pouco à frente (0,20 m no robô real) (ideia do *pure pursuit*), gira com controle proporcional e só avança se estiver apontado para ele. Se há obstáculo muito perto à frente, não avança; se fica sem progresso, recua um pouco e tenta de novo, até três vezes.

Áreas desconhecidas são proibidas na exploração. Nas missões do labirinto conhecido são permitidas com custo três vezes maior, pois o destino é um ponto já sabido.

### 2.4 Exploração por fronteiras

Fronteira é uma célula livre encostada em desconhecido. As fronteiras são agrupadas em componentes conexos e o robô vai à de melhor nota, dada pelo custo do caminho com desconto para grupos grandes. O método foi escolhido por não exigir nenhum conhecimento do labirinto e por se esgotar quando tudo o que é alcançável foi mapeado.

Como a câmera só enxerga para a frente, um mapa completo não garante que o creeper ou a tag tenham sido vistos. Por isso o `Explorador` marca, com raios traçados dentro do campo de visão, as células de chão que a câmera já enquadrou, a até 0,9 m, em pelo menos quatro ciclos. Esse alcance curto obriga o robô a entrar nos becos; com 1,4 m ele os dava por vistos da entrada e não encontrava uma tag no fundo. Quando procura um alvo visual, as manchas não vistas também são candidatas.

Na entrada, o robô se alinha às paredes (média circular, módulo 90°, da direção entre pontos vizinhos do laser) e cria uma parede virtual atrás de si, para não explorar o lado de fora. A saída é reconhecida quando o robô está a mais de 1 m da entrada e o laser mostra um setor contínuo e largo sem obstáculos próximos (no robô real, 145° livres até 1,2 m). Os valores vieram de um cálculo de raios sobre o `map.pgm` da APS 8: dentro do labirinto o maior setor possível é 135°, e fora da porta ele passa de 145°. A posição gravada é a última em que havia parede dos dois lados. Ali o robô cria outra parede virtual, o que permite continuar a busca dentro.

Quando a etapa é procurar a saída, há um destino a mais além das fronteiras. Muitas vezes o laser já enxergou o lado de fora por uma porta, e essa área deixa de ser fronteira; sem isso, o robô explorava o resto do labirinto e saía pela primeira abertura que encontrasse, que podia ser a entrada. Por isso o explorador também procura, no mapa já construído, o ponto livre e alcançável mais barato que passa no mesmo critério da saída (setor largo sem parede, testado sobre o mapa com `Mapa.abertura`) e dá prioridade a ele. Os pontos são testados do mais barato para o mais caro, a cada 0,2 m e no máximo 150 por escolha, para não pesar. O robô não recebe nenhuma informação prévia do labirinto: só usa o que ele mesmo mapeou.

### 2.5 Creeper, AprilTag e garra

O creeper é um bloco de cor (vermelho, verde ou azul). A direção vem da posição na imagem, com a distância focal do `camera_info`, e a distância vem da altura do bloco, trocada pela do laser quando os dois são compatíveis. Oito observações coerentes fixam a posição. O robô navega até um ponto livre ao redor, olhando para ele, e `PegaCreeper` repete a sequência da APS 7: centralizar, aproximar, posicionar e abrir a garra, avançar devagar, fechar e levantar. Se depois disso ainda há um creeper no chão à frente, tenta de novo.

A tag vem de `/tag_list`. Tags alinhadas com um bloco de creeper são descartadas, porque os creepers também têm tags (associação da APS 6). A comparação usa os creepers da mesma imagem em que a tag foi lida: com o robô girando, numa imagem posterior o creeper já está em outro lugar, e a tag de um creeper chegou a ser aceita assim. Só valem tags lidas a até 1,0 m. Creepers do lado de fora, vistos por uma porta, são descartados porque em volta do ponto o mapa mostra um setor largo sem paredes, o mesmo critério da saída. Três observações coerentes, próximas e dentro do labirinto registram ID e posição no mapa, salvos em `~/resultados_projeto/`.

Na entrega o robô abaixa o braço, abre a garra, recua 15 cm, fecha e abaixa. Os comandos da garra não bloqueiam: a espera é feita na máquina de estados, para o laser e o mapa continuarem atualizados.

### 2.6 Labirinto conhecido

As missões 5 e 6 gravam a posição do creeper e da saída no referencial da entrada. As missões 1, 2 e 4 leem esses pontos e vão direto a eles. Se o arquivo não existir ou a navegação falhar, usam a exploração.

## 3. Resultados

### 3.1 Simulação

Todas as missões foram concluídas ao menos uma vez no Gazebo (pista 26B). As missões 1, 5, 6 e 7 também foram concluídas em `lab_real.world`, gerado com as medidas do `map.pgm` da APS 8, que tem passagens de 0,4 a 0,57 m. Em todas, a captura foi substituída pelo nó `garra_simulada`, pois o robô simulado não tem garra móvel.

![Trajetória real e mapa construído na missão 5](docs/sim_missao5.png)

*Missão 5 na simulação: à esquerda a trajetória no labirinto; à direita o mapa construído, no frame do mapa.*

### 3.2 Robô real

> A PREENCHER após os testes: missões conquistadas, condições iniciais de cada vídeo, imagens dos mapas.

| Missão | Classes principais | Condição inicial | Vídeo |
|---|---|---|---|
| 1 | `Missao`, `Navegador` | entrada | ___ |
| 2 | `Navegador`, `PegaCreeper` | entrada | ___ |
| 3 | `SegueLinha` | região inicial / saída | ___ |
| 4 | todas | região inicial | ___ |
| 5 | `Explorador`, `Navegador` | entrada | ___ |
| 6 | `Explorador`, `PegaCreeper` | entrada | ___ |
| 7 | `Explorador` | entrada | ___ |
| 8 | `Explorador`, `SegueLinha`, `EntregaCreeper` | dentro, com o creeper | ___ |
| 9 | todas | região inicial | ___ |

## 4. Dificuldades e limitações

- O laser mostra uma abertura, mas não diz se é a entrada ou a saída. Na missão 8, como o robô começa dentro e sem mapa, sair pela entrada seria contado como saída.
- A detecção da saída depende de haver espaço livre em frente à porta.
- A busca visual marca o chão como visto, não as paredes. Uma tag virada para um lado de onde o robô nunca olhou de perto pode passar despercebida.
- O robô não confirma a captura por sensor: só verifica que o creeper não ficou no chão à sua frente.
- Com o creeper na garra, o freio frontal do laser é desligado, porque a leitura pode ser do próprio creeper.

> A PREENCHER: dificuldades encontradas no robô real.
