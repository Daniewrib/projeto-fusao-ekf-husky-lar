#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
plot_results.py  <caminho/para/<config>_traj.csv>
Regenera os tres graficos (trajetoria, erro de posicao, erro de orientacao)
a partir de um CSV ja gravado pelo metrics_node.
"""
import os
import sys
import csv
import argparse


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv', help='caminho do arquivo *_traj.csv')
    args = ap.parse_args()

    if not os.path.isfile(args.csv):
        sys.exit("Arquivo nao encontrado: %s" % args.csv)
    base = args.csv[:-len('_traj.csv')] if args.csv.endswith('_traj.csv') \
        else os.path.splitext(args.csv)[0]

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    t, gx, gy, ax, ay, pe, ye = [], [], [], [], [], [], []
    with open(args.csv) as f:
        for row in csv.DictReader(f):
            t.append(float(row['t']))
            gx.append(float(row['g_x'])); gy.append(float(row['g_y']))
            ax.append(float(row['fa_x'])); ay.append(float(row['fa_y']))
            pe.append(float(row['pos_err'])); ye.append(float(row['yaw_err_deg']))

    plt.figure()
    plt.plot(gx, gy, linewidth=2, label='ground truth')
    plt.plot(ax, ay, '--', label='filtrado')
    plt.axis('equal'); plt.grid(True); plt.legend()
    plt.xlabel('x [m]'); plt.ylabel('y [m]'); plt.title('Trajetoria')
    plt.savefig(base + '_trajectory.png', dpi=130, bbox_inches='tight'); plt.close()

    plt.figure(); plt.plot(t, pe); plt.grid(True)
    plt.xlabel('tempo [s]'); plt.ylabel('erro [m]'); plt.title('Erro de posicao')
    plt.savefig(base + '_position_error.png', dpi=130, bbox_inches='tight'); plt.close()

    plt.figure(); plt.plot(t, ye); plt.grid(True)
    plt.xlabel('tempo [s]'); plt.ylabel('erro [deg]'); plt.title('Erro de orientacao')
    plt.savefig(base + '_orientation_error.png', dpi=130, bbox_inches='tight'); plt.close()

    print("Graficos salvos em %s_*.png" % base)


if __name__ == '__main__':
    main()
