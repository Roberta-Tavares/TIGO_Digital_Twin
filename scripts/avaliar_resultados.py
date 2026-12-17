#!/usr/bin/env python3
"""
avaliar_resultados.py – Transforma as execuções gravadas em métricas, tabela e gráficos.

Entrada: uma ou mais pastas de execução (criadas por rodar_experimento.sh), cada uma com
  trajetoria.csv  (registrar_trajetoria.py)  – obrigatório
  deteccoes.csv, controle.csv, resumo.json   (yolo_depth_gap.py)  – só nas execuções com YOLO

O controlador de cada pasta é inferido do nome ('yolo' ou 'baseline').

Métricas por execução:
  - distância percorrida (m) e velocidade média (m/s)
  - folga mínima (m) até cada obstáculo do mundo = distância do centro do robô à
    pegada retangular do obstáculo menos o raio aproximado do robô (ROBO_RAIO_M)
  - nº de colisões (episódios com folga <= 0)
  - tempo (s) a menos de 0,5 m de uma pessoa
  - detecções do YOLO por classe, confiança média e latência de inferência

Saída (--saida, padrão resultados/relatorio/):
  resumo.md, metricas_execucoes.csv, mapa_trajetorias.png, folga_minima_por_objeto.png,
  deteccoes_por_classe.png, latencia_yolo.png

Uso:
  python3 scripts/avaliar_resultados.py resultados/*_yolo_* resultados/*_baseline_*
"""
import argparse
import csv
import json
import math
import os
import re
import sys
import xml.etree.ElementTree as ET

import numpy as np

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# Raio aproximado do TIGO (chassi 0,26 x 0,22 m + rodas): usado para converter
# distância centro-obstáculo em folga física.
ROBO_RAIO_M = 0.15

# Pegada (comprimento x largura em m, no referencial do modelo) e classe COCO esperada
# de cada modelo do mundo, identificado pela URI do Fuel ou pelo prefixo do nome.
PEGADAS = {
    'standing%20person': ((0.50, 0.35), 'person'),
    'casual%20female':   ((0.76, 0.33), 'person'),
    'chair':             ((0.55, 0.55), 'chair'),
    'officechairblack':  ((0.65, 0.65), 'chair'),
    'caixa':             ((0.30, 0.35), 'sem classe'),
}

# Paleta de referência (skill dataviz, slots categóricos 1-3) e tintas de texto
COR_CONTROLADOR = {'yolo': '#257de0', 'baseline': '#f47230'}
NOME_CONTROLADOR = {'yolo': 'YOLO + Profundidade + GAP', 'baseline': 'GAP clássico (gap_phase35)'}
COR_CLASSE_OBJ = {'person': '#257de0', 'chair': '#00b894', 'sem classe': '#666666'}
TEXTO = '#191919'
TEXTO_2 = '#666666'
GRADE = '#e5e5e5'


def estilo():
    plt.rcParams.update({
        'font.size': 10, 'axes.edgecolor': GRADE, 'axes.labelcolor': TEXTO_2,
        'xtick.color': TEXTO_2, 'ytick.color': TEXTO_2, 'axes.titlecolor': TEXTO,
        'axes.titleweight': 'bold', 'axes.titlesize': 12, 'axes.grid': True,
        'grid.color': GRADE, 'grid.linewidth': 0.8, 'axes.axisbelow': True,
        'axes.spines.top': False, 'axes.spines.right': False, 'figure.dpi': 130,
        'legend.frameon': False,
    })


# ----------------------------------------------------------------------------
# Mundo: obstáculos e planta do LACEA
# ----------------------------------------------------------------------------
def ler_obstaculos(caminho_mundo):
    raiz = ET.parse(caminho_mundo).getroot()
    mundo = raiz.find('world')
    obst = []
    for inc in mundo.findall('include'):
        nome = (inc.findtext('name') or '').strip()
        uri = (inc.findtext('uri') or '').strip().lower()
        chave = next((k for k in PEGADAS if uri.rstrip('/').endswith('/' + k)), None)
        if not nome or chave is None:
            continue
        pose = [float(v) for v in (inc.findtext('pose') or '0 0 0 0 0 0').split()]
        (comp, larg), classe = PEGADAS[chave]
        obst.append({'nome': nome, 'x': pose[0], 'y': pose[1], 'yaw': pose[5],
                     'comp': comp, 'larg': larg, 'classe': classe})
    for mod in mundo.findall('model'):
        nome = mod.get('name', '')
        if not nome.startswith('caixa'):
            continue
        pose = [float(v) for v in (mod.findtext('pose') or '0 0 0 0 0 0').split()]
        tam = mod.find('.//collision/geometry/box/size')
        comp, larg = (float(v) for v in tam.text.split()[:2]) if tam is not None else PEGADAS['caixa'][0]
        obst.append({'nome': nome, 'x': pose[0], 'y': pose[1], 'yaw': pose[5],
                     'comp': comp, 'larg': larg, 'classe': 'sem classe'})
    return obst


def distancia_ate_retangulo(px, py, o):
    """Distância de pontos (px, py) até um retângulo rotacionado (0 se dentro)."""
    c, s = math.cos(-o['yaw']), math.sin(-o['yaw'])
    dx, dy = px - o['x'], py - o['y']
    lx, ly = c * dx - s * dy, s * dx + c * dy
    ex = np.maximum(np.abs(lx) - o['comp'] / 2.0, 0.0)
    ey = np.maximum(np.abs(ly) - o['larg'] / 2.0, 0.0)
    return np.hypot(ex, ey)


def contornos_lacea(caminho_dae):
    """Polígonos (vista superior) das paredes/móveis do LACEA a partir do .dae."""
    if not os.path.exists(caminho_dae):
        return []
    s = open(caminho_dae).read()
    polis = []
    for corpo in re.findall(r'<geometry id="[^"]*"[^>]*>(.*?)</geometry>', s, re.S):
        fa = re.search(r'<float_array id="[^"]*positions[^"]*"[^>]*>([^<]*)<', corpo)
        if not fa:
            continue
        P = np.array(fa.group(1).split(), float).reshape(-1, 3)
        for tb in re.findall(r'<(?:triangles|polylist)[^>]*>(.*?)</(?:triangles|polylist)>', corpo, re.S):
            passo = max(int(o) for o in re.findall(r'offset="(\d+)"', tb)) + 1
            idx = np.array(re.search(r'<p>([^<]*)</p>', tb).group(1).split(), int)[0::passo]
            vc = re.search(r'<vcount>([^<]*)<', tb)
            cont = np.array(vc.group(1).split(), int) if vc else np.full(len(idx) // 3, 3)
            k = 0
            for n in cont:
                poli = P[idx[k:k + n]]
                k += n
                if poli[:, 2].max() > 0.05:       # ignora o piso
                    polis.append(poli[:, :2])
    return polis


# ----------------------------------------------------------------------------
# Leitura das execuções
# ----------------------------------------------------------------------------
def ler_csv(caminho):
    if not os.path.exists(caminho):
        return []
    with open(caminho, newline='') as f:
        return list(csv.DictReader(f))


def controlador_da_pasta(pasta):
    nome = os.path.basename(os.path.normpath(pasta)).lower()
    if 'baseline' in nome:
        return 'baseline'
    if 'yolo' in nome:
        return 'yolo'
    return 'yolo' if os.path.exists(os.path.join(pasta, 'deteccoes.csv')) else 'baseline'


def avaliar_execucao(pasta, obstaculos):
    traj = ler_csv(os.path.join(pasta, 'trajetoria.csv'))
    if len(traj) < 2:
        print(f"[aviso] {pasta}: trajetoria.csv vazio ou ausente; ignorando.", file=sys.stderr)
        return None
    t = np.array([float(r['t_rel']) for r in traj])
    x = np.array([float(r['x']) for r in traj])
    y = np.array([float(r['y']) for r in traj])
    dt = np.diff(t, prepend=t[0])

    m = {'pasta': pasta, 'controlador': controlador_da_pasta(pasta), 'x': x, 'y': y,
         'duracao_s': float(t[-1] - t[0]),
         'distancia_m': float(np.sum(np.hypot(np.diff(x), np.diff(y))))}
    m['vel_media_ms'] = m['distancia_m'] / m['duracao_s'] if m['duracao_s'] > 0 else 0.0

    folgas = {}
    colisoes = 0
    perto_pessoa = np.zeros_like(t, dtype=bool)
    for o in obstaculos:
        f = distancia_ate_retangulo(x, y, o) - ROBO_RAIO_M
        folgas[o['nome']] = float(f.min())
        em_contato = f <= 0.0
        colisoes += int(np.sum(em_contato[1:] & ~em_contato[:-1]) + int(em_contato[0]))
        if o['classe'] == 'person':
            perto_pessoa |= f < 0.5
    m['folgas'] = folgas
    m['colisoes'] = colisoes
    m['tempo_perto_pessoa_s'] = float(np.sum(dt[perto_pessoa]))

    det = ler_csv(os.path.join(pasta, 'deteccoes.csv'))
    m['deteccoes'] = det
    ctl = ler_csv(os.path.join(pasta, 'controle.csv'))
    lat = [float(r['latencia_yolo_ms']) for r in ctl if r.get('latencia_yolo_ms') not in ('', '0.0', None)]
    m['latencias'] = lat
    if ctl:
        estados = [r['estado'] for r in ctl]
        m['frac_recuo_varredura'] = sum(e != 'NAVEGANDO' for e in estados) / len(estados)
        m['fov_graus'] = float(ctl[-1]['fov_graus'])
    resumo = os.path.join(pasta, 'resumo.json')
    m['resumo'] = json.load(open(resumo)) if os.path.exists(resumo) else None
    return m


# ----------------------------------------------------------------------------
# Gráficos
# ----------------------------------------------------------------------------
def grafico_mapa(execs, obstaculos, polis, saida):
    fig, ax = plt.subplots(figsize=(10, 6.4))
    for p in polis:
        ax.fill(p[:, 0], p[:, 1], color='#d9d9d9', ec='#bdbdbd', lw=0.5, zorder=1)
    for o in obstaculos:
        c, s = math.cos(o['yaw']), math.sin(o['yaw'])
        cx, cy = o['comp'] / 2, o['larg'] / 2
        cantos = np.array([[-cx, -cy], [cx, -cy], [cx, cy], [-cx, cy]])
        rot = cantos @ np.array([[c, s], [-s, c]]) + [o['x'], o['y']]
        ax.fill(rot[:, 0], rot[:, 1], color=COR_CLASSE_OBJ[o['classe']], alpha=0.85, zorder=3,
                ec='white', lw=2)
        # rótulos alternados acima/abaixo do obstáculo para não se sobreporem
        meia_alt = max(abs(o['comp'] * math.sin(o['yaw'])), abs(o['larg'] * math.cos(o['yaw']))) / 2
        acima = obstaculos.index(o) % 2 == 0
        ax.annotate(f"{o['nome']}\n({o['classe']})",
                    (o['x'], o['y'] + (meia_alt + 0.08 if acima else -meia_alt - 0.08)),
                    ha='center', va='bottom' if acima else 'top', fontsize=8, color=TEXTO, zorder=5)
    vistos = set()
    for m in execs:
        ctrl = m['controlador']
        ax.plot(m['x'], m['y'], color=COR_CONTROLADOR[ctrl], lw=2, alpha=0.75, zorder=4,
                label=NOME_CONTROLADOR[ctrl] if ctrl not in vistos else None)
        ax.plot(m['x'][-1], m['y'][-1], 'o', ms=8, color=COR_CONTROLADOR[ctrl], mec='white', mew=2, zorder=6)
        vistos.add(ctrl)
    if execs:
        ax.plot(execs[0]['x'][0], execs[0]['y'][0], marker='^', ms=11, color=TEXTO, mec='white',
                mew=2, zorder=7, label='Início')
    ax.set_aspect('equal')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_title('Trajetórias do TIGO no mundo yolo_semantic (vista superior)', loc='left')
    ax.legend(loc='upper right', fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(saida, 'mapa_trajetorias.png'))
    plt.close(fig)


def grafico_folgas(execs, obstaculos, saida):
    ctrls = [c for c in ('yolo', 'baseline') if any(m['controlador'] == c for m in execs)]
    nomes = [o['nome'] for o in obstaculos]
    largura = 0.8 / max(len(ctrls), 1)
    fig, ax = plt.subplots(figsize=(10, 4.8))
    for i, ctrl in enumerate(ctrls):
        dados = [[m['folgas'][n] for m in execs if m['controlador'] == ctrl] for n in nomes]
        pos = np.arange(len(nomes)) + (i - (len(ctrls) - 1) / 2) * largura
        medias = [np.mean(d) for d in dados]
        ax.bar(pos, medias, width=largura - 0.04, color=COR_CONTROLADOR[ctrl],
               label=f"{NOME_CONTROLADOR[ctrl]} (média)", zorder=2)
        for p, d in zip(pos, dados):
            ax.scatter(np.full(len(d), p), d, s=22, color=TEXTO, zorder=3, lw=0)
            ax.annotate(f"{np.mean(d):.2f}", (p, max(np.mean(d), 0)), xytext=(0, 3),
                        textcoords='offset points', ha='center', fontsize=8, color=TEXTO)
    ax.axhline(0, color=TEXTO_2, lw=1)
    ax.set_xticks(np.arange(len(nomes)))
    ax.set_xticklabels([f"{o['nome']}\n{o['classe']}" for o in obstaculos], fontsize=9)
    ax.set_ylabel('Folga mínima (m)')
    ax.set_title('Folga mínima até cada obstáculo (pontos = execuções individuais)', loc='left')
    ax.legend(fontsize=9, loc='upper left')
    fig.tight_layout()
    fig.savefig(os.path.join(saida, 'folga_minima_por_objeto.png'))
    plt.close(fig)


def agregar_deteccoes(execs):
    agg = {}
    for m in execs:
        for r in m['deteccoes']:
            a = agg.setdefault(r['classe'], {'n': 0, 'conf': 0.0, 'usada': int(r['usada_na_navegacao'])})
            a['n'] += 1
            a['conf'] += float(r['conf'])
    for a in agg.values():
        a['conf_media'] = a['conf'] / a['n']
    return dict(sorted(agg.items(), key=lambda kv: -kv[1]['n']))


def grafico_deteccoes(agg, saida):
    if not agg:
        return False
    classes = list(agg)[::-1]
    n = [agg[c]['n'] for c in classes]
    cores = ['#257de0' if agg[c]['usada'] else '#bdbdbd' for c in classes]
    fig, ax = plt.subplots(figsize=(8, 0.45 * len(classes) + 1.6))
    ax.barh(classes, n, color=cores, height=0.6, zorder=2)
    for i, c in enumerate(classes):
        ax.annotate(f"{agg[c]['n']}  (conf. média {agg[c]['conf_media']:.2f})", (n[i], i),
                    xytext=(4, 0), textcoords='offset points', va='center', fontsize=8, color=TEXTO)
    ax.set_xlabel('Nº de detecções (somadas em todos os ciclos de controle)')
    ax.set_title('Detecções do YOLO por classe  (azul = usada na navegação, cinza = ignorada)',
                 loc='left', fontsize=11)
    ax.grid(axis='y', visible=False)
    ax.set_xlim(0, max(n) * 1.35)
    fig.tight_layout()
    fig.savefig(os.path.join(saida, 'deteccoes_por_classe.png'))
    plt.close(fig)
    return True


def grafico_latencia(execs, saida):
    lat = np.concatenate([np.array(m['latencias']) for m in execs if m['latencias']] or [np.array([])])
    if lat.size == 0:
        return None
    fig, ax = plt.subplots(figsize=(8, 3.6))
    ax.hist(lat, bins=40, color='#257de0', ec='white', lw=1, zorder=2)
    p50, p95 = np.percentile(lat, 50), np.percentile(lat, 95)
    for v, rot in ((p50, 'mediana'), (p95, 'p95')):
        ax.axvline(v, color=TEXTO, lw=1, ls='--')
        ax.annotate(f"{rot} {v:.0f} ms", (v, ax.get_ylim()[1] * 0.92), xytext=(4, 0),
                    textcoords='offset points', fontsize=8, color=TEXTO)
    ax.set_xlabel('Latência de inferência do YOLO (ms)')
    ax.set_ylabel('Ciclos de controle')
    ax.set_title('Latência do YOLO vista pelo laço de controle', loc='left')
    fig.tight_layout()
    fig.savefig(os.path.join(saida, 'latencia_yolo.png'))
    plt.close(fig)
    return {'media': float(lat.mean()), 'p50': float(p50), 'p95': float(p95), 'n': int(lat.size)}


# ----------------------------------------------------------------------------
# Relatório
# ----------------------------------------------------------------------------
def media_dp(v):
    v = np.array(v, float)
    if v.size == 0:
        return '–'
    return f"{v.mean():.2f} ± {v.std(ddof=1):.2f}" if v.size > 1 else f"{v.mean():.2f}"


def escrever_relatorio(execs, obstaculos, agg, lat, saida, mundo):
    with open(os.path.join(saida, 'metricas_execucoes.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['pasta', 'controlador', 'duracao_s', 'distancia_m', 'vel_media_ms', 'colisoes',
                    'tempo_perto_pessoa_s'] + [f"folga_{o['nome']}_m" for o in obstaculos])
        for m in execs:
            w.writerow([m['pasta'], m['controlador'], f"{m['duracao_s']:.1f}", f"{m['distancia_m']:.2f}",
                        f"{m['vel_media_ms']:.3f}", m['colisoes'], f"{m['tempo_perto_pessoa_s']:.1f}"]
                       + [f"{m['folgas'][o['nome']]:.3f}" for o in obstaculos])

    ctrls = [c for c in ('yolo', 'baseline') if any(m['controlador'] == c for m in execs)]
    L = [f"# Resultados – TIGO Digital Twin ({os.path.basename(mundo)})", '',
         f"Execuções avaliadas: {len(execs)} "
         + '(' + ', '.join(f"{sum(m['controlador'] == c for m in execs)} {NOME_CONTROLADOR[c]}" for c in ctrls) + ')',
         f"Raio do robô usado na folga: {ROBO_RAIO_M} m. Valores = média ± desvio-padrão entre execuções.", '',
         '## Navegação', '',
         '| Métrica | ' + ' | '.join(NOME_CONTROLADOR[c] for c in ctrls) + ' |',
         '|---|' + '---|' * len(ctrls)]

    def linha(rotulo, fn):
        L.append(f"| {rotulo} | " + ' | '.join(media_dp([fn(m) for m in execs if m['controlador'] == c])
                                              for c in ctrls) + ' |')
    linha('Duração (s)', lambda m: m['duracao_s'])
    linha('Distância percorrida (m)', lambda m: m['distancia_m'])
    linha('Velocidade média (m/s)', lambda m: m['vel_media_ms'])
    linha('Colisões (episódios)', lambda m: m['colisoes'])
    linha('Tempo a < 0,5 m de pessoa (s)', lambda m: m['tempo_perto_pessoa_s'])
    for o in obstaculos:
        linha(f"Folga mínima – {o['nome']} ({o['classe']}) (m)", lambda m, n=o['nome']: m['folgas'][n])

    if agg:
        L += ['', '## Percepção (YOLO)', '', '| Classe | Detecções | Confiança média | Usada na navegação |',
              '|---|---|---|---|']
        for c, a in agg.items():
            L.append(f"| {c} | {a['n']} | {a['conf_media']:.2f} | {'sim' if a['usada'] else 'não'} |")
    if lat:
        L += ['', f"Latência do YOLO: média {lat['media']:.1f} ms, mediana {lat['p50']:.1f} ms, "
                  f"p95 {lat['p95']:.1f} ms ({lat['n']} ciclos)."]
    fovs = sorted({round(m['fov_graus'], 1) for m in execs if 'fov_graus' in m})
    if fovs:
        L.append(f"FOV horizontal usado (camera_info): {', '.join(map(str, fovs))} graus.")
    L += ['', '## Figuras', '', '![Trajetórias](mapa_trajetorias.png)', '',
          '![Folga mínima](folga_minima_por_objeto.png)']
    if agg:
        L += ['', '![Detecções por classe](deteccoes_por_classe.png)']
    if lat:
        L += ['', '![Latência](latencia_yolo.png)']
    with open(os.path.join(saida, 'resumo.md'), 'w') as f:
        f.write('\n'.join(L) + '\n')
    return '\n'.join(L)


def main():
    ap = argparse.ArgumentParser(description='Avalia execuções gravadas do TIGO')
    ap.add_argument('pastas', nargs='+', help='Pastas de execução (resultados/...)')
    ap.add_argument('--mundo', default=os.path.join(RAIZ, 'worlds', 'yolo_semantic.sdf'))
    ap.add_argument('--saida', default=os.path.join(RAIZ, 'resultados', 'relatorio'))
    args = ap.parse_args()

    estilo()
    os.makedirs(args.saida, exist_ok=True)
    obstaculos = ler_obstaculos(args.mundo)
    polis = contornos_lacea(os.path.join(RAIZ, 'models', 'LACEA_prototipo_sem_chao_v2.dae'))
    execs = [m for m in (avaliar_execucao(p, obstaculos) for p in args.pastas if os.path.isdir(p)) if m]
    if not execs:
        sys.exit('Nenhuma execução válida encontrada.')

    grafico_mapa(execs, obstaculos, polis, args.saida)
    grafico_folgas(execs, obstaculos, args.saida)
    agg = agregar_deteccoes(execs)
    grafico_deteccoes(agg, args.saida)
    lat = grafico_latencia(execs, args.saida)
    print(escrever_relatorio(execs, obstaculos, agg, lat, args.saida, args.mundo))
    print(f"\nRelatório e figuras em: {args.saida}")


if __name__ == '__main__':
    main()
