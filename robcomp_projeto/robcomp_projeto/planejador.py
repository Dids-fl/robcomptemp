"""Planejamento sobre o mapa de ocupacao. Nao usa ROS, so numpy."""
import heapq
import math

import cv2
import numpy as np

LIVRE_MAX = 45     # ocupacao ate aqui conta como livre
OCUPADO_MIN = 60   # a partir daqui conta como parede

CUSTO_DESCONHECIDO = 3.0    # andar em celula desconhecida custa 3 vezes mais
RAIO_PERTO_LIVRE_M = 0.40   # procura uma celula livre ate essa distancia
RAIO_ALVO_M = 0.30          # distancia maxima entre o grupo e onde o robo para
PESO_DIST_ALVO = 4.0        # quanto vale parar perto do grupo
PASSO_ABERTURA_GRAUS = 5
PASSO_VISAO_GRAUS = 2.0

VIZINHOS = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
            (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)),
            (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]


class Mapa:
    """Grade [linha, coluna] = [y, x] com livre / ocupado / desconhecido e custos."""

    def __init__(self, dados, largura, altura, res, ox, oy, cfg,
                 paredes_virtuais=(), obstaculos=()):
        self.res, self.ox, self.oy = res, ox, oy
        grade = np.asarray(dados, dtype=np.int16).reshape(altura, largura)
        self.ocupado = grade >= OCUPADO_MIN
        self.livre = (grade >= 0) & (grade <= LIVRE_MAX)
        # celula pouco observada (entre livre e parede) tambem conta como desconhecida
        self.desconhecido = ~self.ocupado & ~self.livre
        self.forma = grade.shape

        # Distancia de cada celula ate a parede mais proxima (metros)
        base = np.where(self.ocupado, 0, 255).astype(np.uint8)
        for ox_, oy_, raio in obstaculos:
            linha, coluna = self.celula(ox_, oy_)
            cv2.circle(base, (coluna, linha), max(1, int(round(raio / res))), 0, -1)
        self.dist = cv2.distanceTransform(base, cv2.DIST_L2, 5) * res

        # Inflacao dura: o robo nao cabe. Inflacao suave: custa caro, anda no meio.
        self.bloqueado = self.dist < cfg['raio_robo']
        self.virtual = np.zeros(self.forma, np.uint8)
        for (x1, y1, x2, y2) in paredes_virtuais:
            linha1, coluna1 = self.celula(x1, y1)
            linha2, coluna2 = self.celula(x2, y2)
            cv2.line(self.virtual, (coluna1, linha1), (coluna2, linha2), 1, 2)
        self.bloqueado |= self.virtual > 0
        faixa = max(cfg['raio_suave'] - cfg['raio_robo'], 1e-3)
        perto = np.clip((cfg['raio_suave'] - self.dist) / faixa, 0.0, 1.0)
        self.custo = 1.0 + cfg['peso_suave'] * perto ** 2

    # ---------------------------------------------------------- coordenadas
    def celula(self, x, y):
        return int(math.floor((y - self.oy) / self.res)), int(math.floor((x - self.ox) / self.res))

    def ponto(self, linha, coluna):
        return self.ox + (coluna + 0.5) * self.res, self.oy + (linha + 0.5) * self.res

    def dentro(self, linha, coluna):
        return 0 <= linha < self.forma[0] and 0 <= coluna < self.forma[1]

    def perto_livre(self, linha, coluna, passavel, raio=RAIO_PERTO_LIVRE_M):
        """Celula passavel mais proxima (para inicio/destino dentro da inflacao)."""
        alcance = int(raio / self.res)
        melhor, menor_dist = None, 1e9
        for linha_viz in range(linha - alcance, linha + alcance + 1):
            for coluna_viz in range(coluna - alcance, coluna + alcance + 1):
                if self.dentro(linha_viz, coluna_viz) and passavel[linha_viz, coluna_viz]:
                    dist = (linha_viz - linha) ** 2 + (coluna_viz - coluna) ** 2
                    if dist < menor_dist:
                        melhor, menor_dist = (linha_viz, coluna_viz), dist
        return melhor

    # ------------------------------------------------------------- busca
    def busca(self, x, y, destino=None, desconhecido_ok=False):
        """Com destino: A* (heuristica = distancia em linha reta). Sem destino:
        Dijkstra a partir do robo, que da o custo ate toda celula alcancavel.
        Devolve (custos, pais, celula_final)."""
        passavel = ~self.bloqueado & (self.livre | (self.desconhecido if desconhecido_ok else False))
        inicio = self.perto_livre(*self.celula(x, y), passavel)
        if inicio is None:
            return None
        fim = None
        if destino is not None:
            linha, coluna = self.celula(*destino)
            # destino alem do mapa atual: mira a borda; o mapa cresce e replaneja
            linha = min(max(linha, 0), self.forma[0] - 1)
            coluna = min(max(coluna, 0), self.forma[1] - 1)
            fim = self.perto_livre(linha, coluna, passavel)
            if fim is None:
                return None
        custos = np.full(self.forma, np.inf)
        pais = {}
        custos[inicio] = 0.0
        fila = [(0.0, inicio)]
        fechado = np.zeros(self.forma, bool)
        while fila:
            _, (linha, coluna) = heapq.heappop(fila)
            if fechado[linha, coluna]:
                continue
            fechado[linha, coluna] = True
            if (linha, coluna) == fim:
                break
            for d_linha, d_coluna, passo in VIZINHOS:
                linha_viz, coluna_viz = linha + d_linha, coluna + d_coluna
                vizinha = (linha_viz, coluna_viz)
                if not self.dentro(*vizinha) or not passavel[vizinha] or fechado[vizinha]:
                    continue
                extra = CUSTO_DESCONHECIDO if self.desconhecido[vizinha] else 1.0
                novo_custo = custos[linha, coluna] + passo * self.custo[vizinha] * extra
                if novo_custo < custos[vizinha]:
                    custos[vizinha] = novo_custo
                    pais[vizinha] = (linha, coluna)
                    estimativa = 0.0
                    if fim is not None:
                        estimativa = math.hypot(fim[0] - linha_viz, fim[1] - coluna_viz)
                    heapq.heappush(fila, (novo_custo + estimativa, vizinha))
        if fim is not None and not np.isfinite(custos[fim]):
            return None
        return custos, pais, fim

    def caminho(self, x, y, destino, desconhecido_ok=False):
        """Lista de pontos (x, y) ate o destino, ou None."""
        resultado = self.busca(x, y, destino, desconhecido_ok)
        if resultado is None:
            return None
        _, pais, cel = resultado
        pontos = [cel]
        while cel in pais:
            cel = pais[cel]
            pontos.append(cel)
        return [self.ponto(*p) for p in reversed(pontos)]

    # -------------------------------------------------------- exploracao
    def grupos(self, marca, minimo):
        """Componentes conexos de uma mascara com pelo menos `minimo` celulas."""
        quantos, rotulos = cv2.connectedComponents(marca.astype(np.uint8), connectivity=8)
        for k in range(1, quantos):
            cels = np.argwhere(rotulos == k)
            if len(cels) >= minimo:
                yield cels

    def fronteiras(self):
        """Celulas livres que encostam em desconhecido."""
        desc = cv2.dilate(self.desconhecido.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
        return self.livre & desc & (self.virtual == 0) & ~(self.dist < 2 * self.res)

    def alvo_do_grupo(self, cels, custos, raio=RAIO_ALVO_M):
        """Celula alcancavel mais barata perto do grupo -> (custo, (x, y)) ou None.
        A fronteira costuma cair dentro da inflacao, por isso o raio."""
        alcance = int(raio / self.res)
        melhor = None
        for linha, coluna in cels[::max(1, len(cels) // 12)]:
            linha0, coluna0 = max(0, linha - alcance), max(0, coluna - alcance)
            janela = custos[linha0:linha + alcance + 1, coluna0:coluna + alcance + 1]
            if janela.size == 0 or not np.isfinite(janela).any():
                continue
            # perto da fronteira vale mais que perto do robo: senao para cedo demais
            ii, jj = np.indices(janela.shape)
            nota = janela + PESO_DIST_ALVO * np.hypot(ii + linha0 - linha, jj + coluna0 - coluna)
            i, j = np.unravel_index(np.argmin(nota), janela.shape)
            cel = (linha0 + i, coluna0 + j)
            if not self.visada(linha, coluna, *cel):
                continue
            if melhor is None or nota[i, j] < melhor[0]:
                melhor = (float(nota[i, j]), self.ponto(*cel))
        return melhor

    def visada(self, linha1, coluna1, linha2, coluna2):
        """True se nao ha parede (real ou virtual) na reta entre as celulas."""
        passos = max(abs(linha2 - linha1), abs(coluna2 - coluna1), 1)
        linhas = np.round(np.linspace(linha1, linha2, passos + 1)).astype(int)
        colunas = np.round(np.linspace(coluna1, coluna2, passos + 1)).astype(int)
        return not (self.ocupado[linhas, colunas] | (self.virtual[linhas, colunas] > 0)).any()

    def abertura(self, x, y, alcance):
        """Maior setor (graus) visto de (x, y) sem parede ate `alcance` metros.
        Desconhecido conta como livre. Dentro do labirinto ha parede perto em
        quase todas as direcoes; do lado de fora, nao."""
        livre = []
        for angulo in np.radians(np.arange(0, 360, PASSO_ABERTURA_GRAUS)):
            ok = True
            for raio in np.arange(0.0, alcance, self.res):
                linha, coluna = self.celula(x + raio * math.cos(angulo), y + raio * math.sin(angulo))
                if not self.dentro(linha, coluna):
                    break
                if self.ocupado[linha, coluna] or self.virtual[linha, coluna]:
                    ok = False
                    break
            livre.append(ok)
        melhor = atual = 0
        for v in livre + livre:          # dobra a lista: setor pode cruzar o 0 grau
            atual = atual + 1 if v else 0
            melhor = max(melhor, atual)
        return min(melhor, len(livre)) * PASSO_ABERTURA_GRAUS

    def celulas_vistas(self, x, y, yaw, alcance, fov):
        """Celulas livres que a camera enxerga desta pose (raios ate a parede)."""
        vistas = set()
        for angulo in np.arange(yaw - fov / 2, yaw + fov / 2 + 1e-6, math.radians(PASSO_VISAO_GRAUS)):
            for raio in np.arange(0.0, alcance, self.res * 0.8):
                linha, coluna = self.celula(x + raio * math.cos(angulo), y + raio * math.sin(angulo))
                if not self.dentro(linha, coluna) or self.ocupado[linha, coluna] \
                        or self.desconhecido[linha, coluna]:
                    break
                vistas.add((linha, coluna))
        return vistas


def normaliza(a):
    return math.atan2(math.sin(a), math.cos(a))
