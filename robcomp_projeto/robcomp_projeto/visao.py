"""Funcoes puras de visao: recebem imagem, devolvem medidas. Nao usam ROS."""
import cv2
import numpy as np

KERNEL_LINHA = np.ones((5, 5), np.uint8)
KERNEL_CREEPER = np.ones((5, 5), np.uint8)
SALTO_MAX = 0.30      # fracao da largura: quanto o traco pode se afastar do anterior
PESO_ALTURA = 0.3     # quanto vale o traco estar perto do robo (embaixo na imagem)
MARGEM_TAG = 0.5      # fracao da largura do creeper aceita de cada lado


def tracos_da_linha(frame, cfg):
    """Centroides (cx, cy) de cada traco amarelo na parte de baixo da imagem."""
    y0 = int(frame.shape[0] * cfg['roi_inicio'])
    hsv = cv2.cvtColor(frame[y0:], cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(cfg['hsv_min']), np.array(cfg['hsv_max']))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL_LINHA)
    contornos, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    tracos = []
    for contorno in contornos:
        momentos = cv2.moments(contorno)
        if momentos['m00'] > cfg['area_min']:
            tracos.append((momentos['m10'] / momentos['m00'], y0 + momentos['m01'] / momentos['m00']))
    return tracos


def escolhe_traco(tracos, cx_anterior, preferencia, forma, y_ramo):
    """Qual traco seguir. forma = (altura, largura) da imagem.

    'centro': continua no traco anterior (segue reto em cruzamento). So aceita
    tracos a menos de 30% da largura do anterior e prefere os de baixo, mais
    perto do robo; assim um traco distante de outra linha nao o puxa.
    'direita'/'esquerda': numa bifurcacao fica com o ramo daquele lado. So vale para
    tracos abaixo de y_ramo (perto do robo), para nao cortar caminho."""
    altura, largura = forma
    perto = [traco for traco in tracos if traco[1] >= y_ramo]
    if preferencia == 'direita' and perto:
        return max(perto, key=lambda traco: traco[0])
    if preferencia == 'esquerda' and perto:
        return min(perto, key=lambda traco: traco[0])
    validos = [traco for traco in tracos if abs(traco[0] - cx_anterior) < SALTO_MAX * largura]
    if not validos:
        return None
    return min(validos, key=lambda traco: abs(traco[0] - cx_anterior) + PESO_ALTURA * (altura - traco[1]))


def acha_creepers(frame, cfg, focal):
    """Lista de blocos coloridos, do maior para o menor:
    cor, centro, caixa, area, cortado (encosta na borda) e distancia pela altura."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    altura_img, largura_img = frame.shape[:2]
    achados = []
    for cor in cfg['cores']:
        mask = np.zeros((altura_img, largura_img), np.uint8)
        for baixo, alto in cfg['faixas'][cor]:
            mask |= cv2.inRange(hsv, np.array(baixo), np.array(alto))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL_CREEPER)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL_CREEPER)
        contornos, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contorno in contornos:
            area = cv2.contourArea(contorno)
            if area < cfg['area_min']:
                continue
            x, y, w, h = cv2.boundingRect(contorno)
            achados.append({
                'cor': cor, 'cx': x + w / 2, 'cy': y + h / 2, 'caixa': (x, y, w, h),
                'area': area, 'cortado': y <= 1 or y + h >= altura_img - 1,
                'dist': focal * cfg['altura'] / h,
            })
    return sorted(achados, key=lambda achado: -achado['area'])


def tag_e_de_creeper(tag_x, creepers):
    """A tag pertence a um creeper se cair na faixa horizontal do bloco (APS 6)."""
    for creeper in creepers:
        x, _, w, _ = creeper['caixa']
        if x - MARGEM_TAG * w <= tag_x <= x + (1 + MARGEM_TAG) * w:
            return True
    return False
