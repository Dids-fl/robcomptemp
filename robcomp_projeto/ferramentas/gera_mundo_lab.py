"""Gera worlds/lab_real.world: labirinto com as medidas do map.pgm da APS 8.
Uso: python3 ferramentas/gera_mundo_lab.py"""
K = 0.05 / 7.0  # m por pixel da imagem ampliada do mapa
E = 0.04        # espessura das placas
# segmentos (x1, y1, x2, y2) em pixels da imagem (y para baixo)
PAREDES = [
    (480, 178, 741, 178), (741, 178, 741, 677), (490, 677, 741, 677),      # contorno
    (480, 260, 480, 615),                                                   # frente
    (480, 352, 570, 352), (570, 352, 570, 440), (480, 525, 573, 525),
    (655, 197, 655, 348), (652, 428, 652, 595), (652, 595, 741, 595),
    (370, 250, 410, 250), (370, 688, 480, 688),                             # objetos fora
]
POSTES = [(345, 345), (368, 530), (283, 588), (405, 238)]


def mundo(px, py):
    return (px - 480) * K, -(py - 178) * K


def caixa(nome, x, y, sx, sy, h=0.35):
    geo = f'<geometry><box><size>{sx:.3f} {sy:.3f} {h}</size></box></geometry>'
    return (f'<model name="{nome}"><static>true</static><pose>{x:.3f} {y:.3f} {h/2} 0 0 0</pose>'
            f'<link name="l"><collision name="c">{geo}</collision><visual name="v">{geo}'
            '<material><ambient>0.6 0.6 0.55 1</ambient><diffuse>0.6 0.6 0.55 1</diffuse></material>'
            '</visual></link></model>\n')


def main():
    t = '<?xml version="1.0"?>\n<sdf version="1.6"><world name="lab_real">\n' \
        '<include><uri>model://sun</uri></include>\n' \
        '<include><uri>model://ground_plane</uri></include>\n'
    for i, (x1, y1, x2, y2) in enumerate(PAREDES):
        a, b = mundo(x1, y1), mundo(x2, y2)
        t += caixa(f'p{i}', (a[0] + b[0]) / 2, (a[1] + b[1]) / 2,
                   abs(a[0] - b[0]) + E, abs(a[1] - b[1]) + E)
    for i, p in enumerate(POSTES):
        t += caixa(f'poste{i}', *mundo(*p), 0.08, 0.08)
    cx, cy = mundo(698, 260)
    t += f'<include><uri>model://Creepers/creeper_verde_11</uri><pose>{cx:.3f} {cy:.3f} 0 0 0 -1.57</pose></include>\n'
    tx, ty = mundo(520, 385)
    t += f'<include><name>tag_escondida</name><uri>model://Creepers/toten_100</uri><pose>{tx:.3f} {ty:.3f} 0 0 0 0</pose></include>\n'
    t += '</world></sdf>\n'
    with open('worlds/lab_real.world', 'w') as f:
        f.write(t)
    print('creeper', round(cx, 3), round(cy, 3), 'tag', round(tx, 3), round(ty, 3),
          'porta de cima', mundo(500, 220), 'porta de baixo', mundo(500, 645))


if __name__ == '__main__':
    main()
