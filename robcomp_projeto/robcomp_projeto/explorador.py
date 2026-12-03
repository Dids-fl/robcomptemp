"""Acao Explorador: escolhe destinos por fronteiras e manda o Navegador ate la.

Candidatos a destino:
  1. fronteiras: celulas livres encostadas em desconhecido (completa o mapa);
  2. manchas nao vistas: celulas livres que a camera ainda nao enxergou
     (so quando procura creeper ou tag).
Vence o de menor custo de caminho (Dijkstra a partir do robo), com desconto
para grupos maiores.
"""
import math

import numpy as np

from robcomp_projeto.base_action import Acao
from robcomp_projeto.planejador import normaliza
from robcomp_projeto.visao import tag_e_de_creeper


# Escolha de destinos
BONUS_POR_CELULA = 0.02     # desconto na nota por celula do grupo
MAX_CELULAS_BONUS = 30
MIN_CELULAS_VISUAL = 6
RAIO_IGNORADO_M = 0.20      # destino a menos disso de um que falhou e ignorado
TOL_DESTINO_M = 0.15
REAVALIA_S = 2.0
VIZINHANCA_CELULAS = 4
ESPERA_MAPA_S = 1.5
ESPERA_SEM_OPCAO_S = 4.0
MAX_PASSADAS = 3
VEL_GIRO_RAD_S = 0.6
# Portas (paredes virtuais)
MEIA_PORTA_M = 0.60
RECUO_ENTRADA_M = 0.20
AVANCO_SAIDA_M = 0.25
CICLOS_FORA = 4
SOLEIRA_MAX_M = 1.2
FOLGA_FORA_M = 0.30
FOLGA_FRONTEIRA_M = -0.15
FAIXA_PORTA_M = 0.8
ALCANCE_FORA_M = 4.0
# Observacoes
FRACAO_LASER = 0.35         # laser e camera concordam se diferem menos que isso
OBS_CREEPER = 8
DESVIO_CREEPER_M = 0.15
DESVIO_TAG_M = 0.20
IDADE_IMAGEM_S = 0.3
RECUO_FORA_M = 0.15
# Busca da saida: ponto livre ja mapeado que "parece lado de fora"
DIST_PAREDE_FORA_M = 0.5    # so testa celulas a pelo menos isso de qualquer parede
PASSO_FORA_CELULAS = 4      # amostra a cada 4 celulas (0,2 m)
MAX_TESTES_FORA = 150       # limite de pontos testados por escolha
PRIORIDADE_FORA = 100.0     # desconto na nota: prefere o ponto 'de fora' as fronteiras


class Explorador(Acao):
    def __init__(self, percepcao, navegador):
        super().__init__('explorador', percepcao)
        self.nav = navegador
        self.par = self.cfg['explora']
        self.entrada = None       # (x, y, yaw) no mapa
        self.saida = None
        self.vistas = {}          # celula -> em quantos ciclos a camera a viu
        self.obs_creeper = {}     # cor -> [(x, y)]
        self.creeper = None       # (x, y, cor)
        self.obs_tag = {}         # id -> [(x, y)]
        self.tag = None           # (id, x, y)
        self.ignorados = []       # destinos que falharam
        self.n_fora = 0
        self.soleira = None       # ultima pose com parede dos dois lados
        self.state_machine.update({
            'escolher': self.escolher, 'ir': self.ir, 'esperar': self.esperar, 'girar': self.girar})

    # -------------------------------------------------------------- controle
    def reset(self, buscar_visual, parar_se, buscar_saida=False):
        """buscar_visual: cobre o labirinto com a camera. parar_se: funcao -> bool.
        buscar_saida: tambem vai ate pontos ja mapeados que parecem lado de fora."""
        self.buscar_visual = buscar_visual
        self.buscar_saida = buscar_saida
        self.parar_se = parar_se
        self.passadas = 0
        self.t_sem_alvo = None
        self.inicia('escolher')

    def control(self):
        if self.sem_sensores():
            return
        if self.robot_state in ('escolher', 'ir', 'esperar', 'girar') and self.parar_se():
            self.nav.cancela()
            self.termina()
        self.state_machine[self.robot_state]()
        if self.robot_state != 'ir':      # em 'ir' quem publica e o Navegador
            self.cmd_vel_pub.publish(self.twist)

    def cancela(self):
        self.nav.cancela()
        super().cancela()

    def escolher(self):
        self.twist.linear.x = self.twist.angular.z = 0.0
        pose, mapa = self.p.pose(), self.p.mapa()
        if pose is None or mapa is None:
            return
        resultado = mapa.busca(pose[0], pose[1])
        if resultado is None:
            return
        custos = resultado[0]
        opcoes = []
        for cels in mapa.grupos(self.fronteiras(mapa), self.par['fronteira_min']):
            self.adiciona(opcoes, mapa, cels, custos, 'fronteira')
        if self.buscar_visual:
            for cels in mapa.grupos(self.nao_vistas(mapa, custos), MIN_CELULAS_VISUAL):
                self.adiciona(opcoes, mapa, cels, custos, 'visual')
        if self.buscar_saida:
            cel = self.parece_fora(mapa, custos)
            if cel is not None:
                n = len(opcoes)
                self.adiciona(opcoes, mapa, [cel], custos, 'fora')
                if len(opcoes) > n:   # e o proprio objetivo: vale mais que qualquer fronteira
                    nota, ponto, centro, tipo = opcoes[-1]
                    opcoes[-1] = (nota - PRIORIDADE_FORA, ponto, centro, tipo)
        if not opcoes:
            self.sem_opcao()
            return
        self.t_sem_alvo = None
        _, self.alvo, self.centro, tipo = min(opcoes, key=lambda opcao: opcao[0])
        self.tipo = tipo
        self.get_logger().info(
            f'{len(opcoes)} destinos; indo para {tipo} em ({self.alvo[0]:.2f}, {self.alvo[1]:.2f})')
        yaw = None
        if math.hypot(self.centro[0] - self.alvo[0], self.centro[1] - self.alvo[1]) > 0.05:
            yaw = math.atan2(self.centro[1] - self.alvo[1], self.centro[0] - self.alvo[0])
        self.nav.reset(self.alvo, yaw=yaw if tipo == 'visual' else None, tol=TOL_DESTINO_M)
        self.t_ida = self.agora()
        self.muda('ir')

    def adiciona(self, opcoes, mapa, cels, custos, tipo):
        alvo = mapa.alvo_do_grupo(cels, custos)
        if alvo is None:
            return
        custo, ponto = alvo
        meio = cels[len(cels) // 2]
        centro = mapa.ponto(*meio)
        if any(math.dist(centro, ignorado) < RAIO_IGNORADO_M for ignorado in self.ignorados):
            return
        nota = custo * mapa.res - BONUS_POR_CELULA * min(len(cels), MAX_CELULAS_BONUS)
        opcoes.append((nota, ponto, centro, tipo))

    def sem_opcao(self):
        """Nada alcancavel: espera o mapa assentar; depois libera os destinos que
        falharam e, se ainda procura algo, zera a cobertura da camera."""
        if self.t_sem_alvo is None:
            self.t_sem_alvo = self.agora()
        elif self.agora() - self.t_sem_alvo > ESPERA_SEM_OPCAO_S:
            self.t_sem_alvo = None
            self.passadas += 1
            self.get_logger().warn(f'Sem destinos; nova passada ({self.passadas}).')
            self.ignorados = []
            self.vistas = {}
            if self.passadas > MAX_PASSADAS:
                self.termina('falha')

    def ir(self):
        if self.nav.robot_state == 'done':
            if self.nav.resultado != 'ok':
                self.ignorados.append(self.centro)
                self.muda('escolher')
            else:
                # chegou: se o alvo continua nao resolvido, da uma volta olhando
                self.chegou()
            return
        # reavalia: o alvo pode ter sido revelado no caminho
        if self.agora() - self.t_ida > REAVALIA_S:
            self.t_ida = self.agora()
            if not self.ainda_interessa():
                self.nav.cancela()
                self.muda('escolher')

    def fronteiras(self, mapa):
        """Fronteiras do labirinto, sem as que ficam na soleira das portas."""
        mascara = mapa.fronteiras()
        for linha, coluna in np.argwhere(mascara):
            if self.fora(mapa.ponto(linha, coluna), folga=FOLGA_FRONTEIRA_M):
                mascara[linha, coluna] = False
        return mascara

    def parece_fora(self, mapa, custos):
        """Celula livre e alcancavel mais barata que, vista do mapa, ja parece o lado de
        fora (setor largo sem parede, o mesmo criterio da saida). Serve quando o laser
        ja enxergou a saida por uma porta: essa area nao e mais fronteira, mas e para
        la que o robo precisa ir. Nao usa nenhuma informacao previa do labirinto."""
        marca = mapa.livre & np.isfinite(custos) & (mapa.dist > DIST_PAREDE_FORA_M)
        amostra = np.zeros_like(marca)
        amostra[::PASSO_FORA_CELULAS, ::PASSO_FORA_CELULAS] = True
        cels = np.argwhere(marca & amostra)
        if len(cels) == 0:
            return None
        ordem = np.argsort(custos[cels[:, 0], cels[:, 1]])
        setor = self.par['saida_setor']
        for linha, coluna in cels[ordem[:MAX_TESTES_FORA]]:
            ponto = mapa.ponto(linha, coluna)
            if self.fora(ponto, folga=0.0):          # alem da entrada (ou da saida)
                continue
            if self.entrada is not None and math.dist(ponto, self.entrada[:2]) < self.par['saida_longe']:
                continue
            if any(math.dist(ponto, ignorado) < RAIO_IGNORADO_M for ignorado in self.ignorados):
                continue
            if mapa.abertura(ponto[0], ponto[1], self.par['saida_dist']) > setor:
                return (int(linha), int(coluna))
        return None

    def ainda_interessa(self):
        mapa = self.p.mapa()
        if self.tipo == 'fora':
            return self.saida is None
        if self.tipo == 'fronteira':
            mascara = self.fronteiras(mapa)
        else:
            mascara = self.nao_vistas(mapa, None)
        linha, coluna = mapa.celula(*self.centro)
        n = VIZINHANCA_CELULAS
        vizinhanca = mascara[max(0, linha - n):linha + n + 1, max(0, coluna - n):coluna + n + 1]
        return bool(vizinhanca.any())

    def chegou(self):
        """Fronteira: o laser ja ve 360 graus, basta esperar o mapa atualizar.
        Mancha visual: gira, porque a camera so enxerga para a frente."""
        if self.tipo in ('fronteira', 'fora'):
            self.t_chegada = self.agora()
            self.muda('esperar')
        elif self.ainda_interessa():
            self.girado = 0.0
            self.yaw_ant = self.p.odom[2]
            self.muda('girar')
        else:
            self.muda('escolher')

    def esperar(self):
        if self.agora() - self.t_chegada > ESPERA_MAPA_S:
            if self.ainda_interessa():
                self.ignorados.append(self.centro)
            self.muda('escolher')

    def girar(self):
        """Uma volta completa no lugar, olhando em redor."""
        yaw = self.p.odom[2]
        self.girado += abs(normaliza(yaw - self.yaw_ant))
        self.yaw_ant = yaw
        if self.girado > 2 * math.pi:
            if self.ainda_interessa():
                self.ignorados.append(self.centro)
            self.muda('escolher')
            return
        self.twist.angular.z = VEL_GIRO_RAD_S

    # ---------------------------------------------------- cobertura da camera
    def chave(self, mapa, linha, coluna):
        # indice absoluto: a origem do mapa muda quando o Cartographer o aumenta
        return (int(round(mapa.oy / mapa.res)) + linha, int(round(mapa.ox / mapa.res)) + coluna)

    def marca_vistas(self):
        pose, mapa = self.p.pose(), self.p.mapa()
        if pose is None or mapa is None:
            return
        fov = math.radians(self.par['fov_graus'])
        for linha, coluna in mapa.celulas_vistas(*pose, self.par['alcance_visao'], fov):
            chave = self.chave(mapa, linha, coluna)
            self.vistas[chave] = self.vistas.get(chave, 0) + 1

    def nao_vistas(self, mapa, custos):
        marca = mapa.livre & ~mapa.bloqueado
        if custos is not None:
            marca &= np.isfinite(custos)
        for linha, coluna in np.argwhere(marca):
            if self.vistas.get(self.chave(mapa, linha, coluna), 0) >= self.par['ciclos_visto']:
                marca[linha, coluna] = False
        return marca

    # --------------------------------------------------------- observacoes
    def fecha_porta(self, x, y, yaw, meia=MEIA_PORTA_M):
        """Parede virtual perpendicular a `yaw` passando por (x, y)."""
        dx, dy = -math.sin(yaw) * meia, math.cos(yaw) * meia
        self.p.paredes_virtuais.append((x - dx, y - dy, x + dx, y + dy))

    def define_entrada(self, pose):
        self.entrada = pose
        x, y, yaw = pose
        self.fecha_porta(x - RECUO_ENTRADA_M * math.cos(yaw), y - RECUO_ENTRADA_M * math.sin(yaw), yaw)

    def observa(self):
        """Roda sempre que o robo esta no labirinto, qualquer que seja a acao ativa."""
        self.marca_vistas()
        self.observa_saida()
        self.observa_creeper()
        self.observa_tag()

    def observa_saida(self):
        if self.saida is not None or self.p.leituras is None:
            return
        pose = self.p.pose()
        if pose is None:
            return
        esq, dir_ = self.p.dist_paredes()
        lim = self.cfg['linha']['largura_entrada']
        if esq < lim and dir_ < lim:
            self.soleira = pose
        longe = self.entrada is None or math.hypot(
            pose[0] - self.entrada[0], pose[1] - self.entrada[1]) > self.par['saida_longe']
        larg, centro = self.p.setor_livre(self.par['saida_dist'])
        if longe and larg > math.radians(self.par['saida_setor']):
            self.n_fora += 1
        else:
            self.n_fora = 0
        if self.n_fora >= CICLOS_FORA:
            yaw = normaliza(pose[2] + centro)
            # a porta segue a direcao das paredes: arredonda para multiplo de 90 graus
            base = pose[2] + self.p.orientacao_paredes()
            yaw = normaliza(base + round(normaliza(yaw - base) / (math.pi / 2)) * math.pi / 2)
            # a porta e onde ainda havia parede dos dois lados, se foi ha pouco
            porta = pose
            if self.soleira is not None and math.hypot(
                    pose[0] - self.soleira[0], pose[1] - self.soleira[1]) < SOLEIRA_MAX_M:
                porta = self.soleira
            self.saida = (porta[0], porta[1], yaw)
            self.get_logger().info(f'SAIDA encontrada em ({porta[0]:.2f}, {porta[1]:.2f})')
            self.fecha_porta(porta[0] + AVANCO_SAIDA_M * math.cos(yaw),
                             porta[1] + AVANCO_SAIDA_M * math.sin(yaw), yaw)
            # o que foi visto para fora da porta nao vale
            self.obs_tag = {k: [o for o in v if not self.fora(o)] for k, v in self.obs_tag.items()}
            self.obs_creeper = {k: [o for o in v if not self.fora(o)]
                                for k, v in self.obs_creeper.items()}

    def fora(self, ponto, folga=FOLGA_FORA_M):
        """True se o ponto fica alem da saida ou aquem da entrada (faixa na frente
        da porta). folga > 0 tolera um pouco para fora; < 0 exclui um pouco de dentro."""
        for porta, sinal in ((self.saida, 1), (self.entrada, -1)):
            if porta is None:
                continue
            dx, dy = ponto[0] - porta[0], ponto[1] - porta[1]
            alem = sinal * (dx * math.cos(porta[2]) + dy * math.sin(porta[2]))
            lado = abs(-dx * math.sin(porta[2]) + dy * math.cos(porta[2]))
            if alem > folga and lado < max(FAIXA_PORTA_M, 2.0 * alem) and alem < ALCANCE_FORA_M:
                return True
        return False

    def distancia(self, ang, dist_camera):
        """Distancia ao centro do robo. Se o laser ve algo parecido nessa direcao,
        usa o laser, que e mais preciso que a camera."""
        d = dist_camera + self.cfg['camera']['avanco']
        laser = self.p.dist(math.degrees(ang), 3)
        return laser if abs(laser - d) < FRACAO_LASER * d else d

    def do_lado_de_fora(self, ponto, pose):
        """Creeper fora do labirinto, visto por uma porta: ao redor dele ha um setor
        largo sem paredes, como no criterio da saida."""
        mapa = self.p.mapa()
        if mapa is None:
            return False
        # recua um pouco na direcao do robo, para nao comecar dentro da parede
        dist = math.hypot(ponto[0] - pose[0], ponto[1] - pose[1])
        fracao = max(0.0, (dist - RECUO_FORA_M) / dist) if dist > 0 else 1.0
        x, y = pose[0] + fracao * (ponto[0] - pose[0]), pose[1] + fracao * (ponto[1] - pose[1])
        return mapa.abertura(x, y, self.par['saida_dist']) > self.par['saida_setor']

    def observa_creeper(self):
        if self.creeper is not None or self.agora() - self.p.t_img > IDADE_IMAGEM_S:
            return
        for creeper in self.p.creepers:
            if creeper['cortado'] or creeper['dist'] > self.cfg['creeper']['dist_max']:
                continue
            dist = self.distancia(creeper['ang'], creeper['dist'])
            ponto = self.p.projeta(creeper['ang'], dist)
            if ponto is None or self.fora(ponto) or self.do_lado_de_fora(ponto, self.p.pose()):
                continue
            observacoes = self.obs_creeper.setdefault(creeper['cor'], [])
            observacoes.append(ponto)
            if len(observacoes) >= OBS_CREEPER:
                recentes = np.array(observacoes[-OBS_CREEPER:])
                if recentes.std(axis=0).max() < DESVIO_CREEPER_M:
                    x, y = np.median(recentes, axis=0)
                    self.creeper = (float(x), float(y), creeper['cor'])
                    self.get_logger().info(f'CREEPER {creeper["cor"]} em ({x:.2f}, {y:.2f})')

    def observa_tag(self):
        """Tag escondida = tag que nao esta em cima de um creeper (na imagem do mesmo
        instante), a ate tag.dist_max, dentro das portas e vista em varias
        mensagens com posicao coerente."""
        novas, self.p.tags_novas = self.p.tags_novas, []
        if self.tag is not None:
            return
        for tag, pose, creepers in novas:
            if tag['dist'] > self.cfg['tag']['dist_max'] or tag_e_de_creeper(tag['x_px'], creepers):
                continue
            ponto = self.p.projeta(tag['ang'], self.distancia(tag['ang'], tag['dist']), pose)
            if self.fora(ponto):
                continue
            observacoes = self.obs_tag.setdefault(tag['id'], [])
            observacoes.append(ponto)
            recentes = np.array(observacoes[-self.cfg['tag']['observacoes']:])
            if len(recentes) >= self.cfg['tag']['observacoes'] and recentes.std(axis=0).max() < DESVIO_TAG_M:
                x, y = np.median(recentes, axis=0)
                self.tag = (tag['id'], float(x), float(y))
                self.get_logger().info(
                    f'APRILTAG {tag["id"]} em ({x:.2f}, {y:.2f}), lida a {tag["dist"]:.2f} m')
                return
