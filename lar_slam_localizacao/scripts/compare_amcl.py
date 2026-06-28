#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
compare_amcl.py  [--dir <pasta>]
Le todos os *_traj.csv da pasta de resultados (ex.: amcl_gmapping, amcl_hector),
imprime uma tabela comparativa e salva graficos comparando a localizacao AMCL
obtida em cada mapa.
"""
import os
import csv
import glob
import math
import argparse


def load_traj(path):
    t, gx, gy, px, py, pe, ye = [], [], [], [], [], [], []
    with open(path) as f:
        for row in csv.DictReader(f):
            t.append(float(row['t']))
            gx.append(float(row['g_x'])); gy.append(float(row['g_y']))
            px.append(float(row['pa_x'])); py.append(float(row['pa_y']))
            pe.append(float(row['pos_err'])); ye.append(float(row['yaw_err_deg']))
    return dict(t=t, gx=gx, gy=gy, px=px, py=py, pe=pe, ye=ye)


def stats(d):
    n = len(d['pe'])
    rmse = math.sqrt(sum(e * e for e in d['pe']) / n)
    mean = sum(d['pe']) / n
    final = d['pe'][-1]
    p95 = sorted(d['pe'])[int(0.95 * (n - 1))]
    yaw_rmse = math.sqrt(sum(e * e for e in d['ye']) / n)
    return rmse, mean, final, p95, yaw_rmse


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', default=os.path.expanduser('~/lar_amcl_results'))
    args = ap.parse_args()

    files = sorted(glob.glob(os.path.join(args.dir, '*_traj.csv')))
    if not files:
        print("Nenhum *_traj.csv encontrado em", args.dir)
        return

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    names, datas = [], []
    print("\n%-22s %9s %9s %9s %9s %12s" %
          ("config", "RMSE[m]", "media[m]", "final[m]", "p95[m]", "yawRMSE[deg]"))
    print("-" * 78)
    for fp in files:
        name = os.path.basename(fp).replace('_traj.csv', '')
        d = load_traj(fp)
        rmse, mean, final, p95, yaw_rmse = stats(d)
        names.append(name); datas.append((d, rmse))
        print("%-22s %9.4f %9.4f %9.4f %9.4f %12.3f" %
              (name, rmse, mean, final, p95, yaw_rmse))
    print()

    plt.figure()
    plt.plot(datas[0][0]['gx'], datas[0][0]['gy'], 'k', linewidth=2, label='ground truth')
    for name, (d, _) in zip(names, datas):
        plt.plot(d['px'], d['py'], '--', label=name)
    plt.axis('equal'); plt.grid(True); plt.legend()
    plt.xlabel('x [m]'); plt.ylabel('y [m]'); plt.title('Localizacao AMCL - comparacao')
    out1 = os.path.join(args.dir, 'comparison_trajectories.png')
    plt.savefig(out1, dpi=130, bbox_inches='tight'); plt.close()

    plt.figure()
    xs = list(range(len(names)))
    plt.bar(xs, [d[1] for d in datas])
    plt.xticks(xs, names, rotation=15, ha='right')
    plt.ylabel('RMSE de posicao [m]'); plt.title('RMSE do AMCL por mapa')
    plt.grid(True, axis='y')
    out2 = os.path.join(args.dir, 'comparison_rmse.png')
    plt.savefig(out2, dpi=130, bbox_inches='tight'); plt.close()

    plt.figure()
    for name, (d, _) in zip(names, datas):
        plt.plot(d['t'], d['pe'], label=name)
    plt.grid(True); plt.legend()
    plt.xlabel('tempo [s]'); plt.ylabel('erro de posicao [m]')
    plt.title('Erro de localizacao ao longo do tempo')
    out3 = os.path.join(args.dir, 'comparison_position_error.png')
    plt.savefig(out3, dpi=130, bbox_inches='tight'); plt.close()

    print("Graficos salvos:")
    for o in (out1, out2, out3):
        print("  ", o)


if __name__ == '__main__':
    main()
