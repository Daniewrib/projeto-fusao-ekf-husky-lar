#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
compare_configs.py  [--dir <pasta_de_resultados>]
Le todos os *_traj.csv da pasta de resultados, imprime uma tabela comparativa
e salva graficos comparando as tres configuracoes:
  - comparison_trajectories.png
  - comparison_rmse.png
  - comparison_position_error.png
"""
import os
import csv
import glob
import math
import argparse


def load_traj(path):
    t, gx, gy, ax, ay, pe, ye = [], [], [], [], [], [], []
    with open(path) as f:
        for row in csv.DictReader(f):
            t.append(float(row['t']))
            gx.append(float(row['g_x'])); gy.append(float(row['g_y']))
            ax.append(float(row['fa_x'])); ay.append(float(row['fa_y']))
            pe.append(float(row['pos_err'])); ye.append(float(row['yaw_err_deg']))
    return dict(t=t, gx=gx, gy=gy, ax=ax, ay=ay, pe=pe, ye=ye)


def summarize(d):
    n = len(d['pe'])
    rmse = math.sqrt(sum(e * e for e in d['pe']) / n)
    mean = sum(d['pe']) / n
    final = d['pe'][-1]
    yaw_rmse = math.sqrt(sum(e * e for e in d['ye']) / n)
    return rmse, mean, final, yaw_rmse


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', default=os.path.expanduser('~/lar_kalman_results'))
    args = ap.parse_args()

    files = sorted(glob.glob(os.path.join(args.dir, '*_traj.csv')))
    if not files:
        print("Nenhum *_traj.csv encontrado em", args.dir)
        return

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    names, datas = [], []
    print("\n%-28s %10s %10s %10s %12s" %
          ("config", "RMSE[m]", "media[m]", "final[m]", "yawRMSE[deg]"))
    print("-" * 74)
    for fp in files:
        name = os.path.basename(fp).replace('_traj.csv', '')
        d = load_traj(fp)
        rmse, mean, final, yaw_rmse = summarize(d)
        names.append(name)
        datas.append((d, rmse))
        print("%-28s %10.4f %10.4f %10.4f %12.3f" %
              (name, rmse, mean, final, yaw_rmse))
    print()

    # Trajetorias sobrepostas
    plt.figure()
    plt.plot(datas[0][0]['gx'], datas[0][0]['gy'], 'k', linewidth=2, label='ground truth')
    for name, (d, _) in zip(names, datas):
        plt.plot(d['ax'], d['ay'], '--', label=name)
    plt.axis('equal'); plt.grid(True); plt.legend()
    plt.xlabel('x [m]'); plt.ylabel('y [m]'); plt.title('Trajetorias - comparacao')
    out1 = os.path.join(args.dir, 'comparison_trajectories.png')
    plt.savefig(out1, dpi=130, bbox_inches='tight'); plt.close()

    # Barras de RMSE
    plt.figure()
    xs = list(range(len(names)))
    plt.bar(xs, [d[1] for d in datas])
    plt.xticks(xs, names, rotation=20, ha='right')
    plt.ylabel('RMSE de posicao [m]'); plt.title('RMSE por configuracao')
    plt.grid(True, axis='y')
    out2 = os.path.join(args.dir, 'comparison_rmse.png')
    plt.savefig(out2, dpi=130, bbox_inches='tight'); plt.close()

    # Erro de posicao no tempo
    plt.figure()
    for name, (d, _) in zip(names, datas):
        plt.plot(d['t'], d['pe'], label=name)
    plt.grid(True); plt.legend()
    plt.xlabel('tempo [s]'); plt.ylabel('erro de posicao [m]')
    plt.title('Erro de posicao ao longo do tempo')
    out3 = os.path.join(args.dir, 'comparison_position_error.png')
    plt.savefig(out3, dpi=130, bbox_inches='tight'); plt.close()

    print("Graficos salvos:")
    for o in (out1, out2, out3):
        print("  ", o)


if __name__ == '__main__':
    main()
