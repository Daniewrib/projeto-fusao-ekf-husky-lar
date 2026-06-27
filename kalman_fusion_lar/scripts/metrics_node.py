#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
metrics_node.py
---------------
Compara /odometry/filtered (saida do EKF) com /gt/odom (ground truth do Gazebo)
e gera, ao encerrar (Ctrl+C), as metricas e os graficos do experimento.

Metricas: RMSE de posicao, erro medio, erro maximo, erro final e
erro/RMSE de orientacao (yaw). O /gt/odom NUNCA entra no filtro;
e usado apenas para avaliacao.

Parametros (~privados):
  config_name     nome usado nos arquivos de saida   (str)
  output_dir      pasta de saida                      (str)
  filtered_topic  topico do EKF                       (default /odometry/filtered)
  gt_topic        topico de ground truth              (default /gt/odom)
  align_origin    alinha a origem (1a pose) p/ comparacao justa (bool, default true)
  match_tolerance tolerancia de casamento temporal [s] (default 0.1)
  make_plots      gerar PNGs com matplotlib           (bool, default true)
"""
import os
import csv
import math
import bisect
import threading

import rospy
from nav_msgs.msg import Odometry


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class MetricsNode(object):
    def __init__(self):
        self.config_name = rospy.get_param('~config_name', 'config')
        self.output_dir = os.path.expanduser(
            rospy.get_param('~output_dir', '~/lar_kalman_results'))
        self.filtered_topic = rospy.get_param('~filtered_topic', '/odometry/filtered')
        self.gt_topic = rospy.get_param('~gt_topic', '/gt/odom')
        self.align_origin = bool(rospy.get_param('~align_origin', True))
        self.match_tol = float(rospy.get_param('~match_tolerance', 0.1))
        self.make_plots = bool(rospy.get_param('~make_plots', True))

        if not os.path.isdir(self.output_dir):
            os.makedirs(self.output_dir)

        self.lock = threading.Lock()
        self.gt_t = []            # timestamps do ground truth (ordenados)
        self.gt_data = []         # (x, y, yaw)
        self.pairs = []           # (t, fx, fy, fyaw, gx, gy, gyaw)
        self.finalized = False

        rospy.Subscriber(self.gt_topic, Odometry, self.gt_cb, queue_size=500)
        rospy.Subscriber(self.filtered_topic, Odometry, self.filt_cb, queue_size=500)
        rospy.on_shutdown(self.finalize)

        rospy.loginfo("[metrics] config='%s'  saida=%s", self.config_name, self.output_dir)
        rospy.loginfo("[metrics] comparando %s  x  %s",
                      self.filtered_topic, self.gt_topic)
        rospy.loginfo("[metrics] dirija o robo e pressione Ctrl+C para gerar os resultados.")

    def gt_cb(self, msg):
        t = msg.header.stamp.to_sec()
        p = msg.pose.pose
        yaw = yaw_from_quat(p.orientation)
        with self.lock:
            if self.gt_t and t < self.gt_t[-1]:
                idx = bisect.bisect_left(self.gt_t, t)
                self.gt_t.insert(idx, t)
                self.gt_data.insert(idx, (p.position.x, p.position.y, yaw))
            else:
                self.gt_t.append(t)
                self.gt_data.append((p.position.x, p.position.y, yaw))

    def filt_cb(self, msg):
        t = msg.header.stamp.to_sec()
        p = msg.pose.pose
        fyaw = yaw_from_quat(p.orientation)
        with self.lock:
            if not self.gt_t:
                return
            i = bisect.bisect_left(self.gt_t, t)
            best = None
            for j in (i - 1, i):
                if 0 <= j < len(self.gt_t):
                    dt = abs(self.gt_t[j] - t)
                    if best is None or dt < best[0]:
                        best = (dt, j)
            if best is None or best[0] > self.match_tol:
                return
            gx, gy, gyaw = self.gt_data[best[1]]
            self.pairs.append((t, p.position.x, p.position.y, fyaw, gx, gy, gyaw))

    def finalize(self):
        with self.lock:
            if self.finalized:
                return
            self.finalized = True
            pairs = list(self.pairs)

        if len(pairs) < 2:
            rospy.logwarn("[metrics] poucas amostras pareadas (%d). "
                          "Os topicos %s e %s estao publicando?",
                          len(pairs), self.filtered_topic, self.gt_topic)
            return

        t0 = pairs[0][0]
        if self.align_origin:
            _, fx0, fy0, fyaw0, gx0, gy0, gyaw0 = pairs[0]
            dyaw = wrap_angle(gyaw0 - fyaw0)
            c, s = math.cos(dyaw), math.sin(dyaw)
        else:
            fx0 = fy0 = fyaw0 = gx0 = gy0 = dyaw = 0.0
            c, s = 1.0, 0.0

        rows = []
        sq_err = sq_yaw = max_err = path_len = 0.0
        prev_g = None
        for (t, fx, fy, fyaw, gx, gy, gyaw) in pairs:
            if self.align_origin:
                ddx, ddy = fx - fx0, fy - fy0
                ax = gx0 + (c * ddx - s * ddy)
                ay = gy0 + (s * ddx + c * ddy)
                ayaw = wrap_angle(fyaw + dyaw)
            else:
                ax, ay, ayaw = fx, fy, fyaw
            pe = math.hypot(ax - gx, ay - gy)
            ye = wrap_angle(ayaw - gyaw)
            sq_err += pe * pe
            sq_yaw += ye * ye
            max_err = max(max_err, pe)
            if prev_g is not None:
                path_len += math.hypot(gx - prev_g[0], gy - prev_g[1])
            prev_g = (gx, gy)
            rows.append((t - t0, fx, fy, fyaw, gx, gy, gyaw,
                         ax, ay, ayaw, pe, math.degrees(ye)))

        n = len(rows)
        rmse = math.sqrt(sq_err / n)
        mean_err = sum(r[10] for r in rows) / n
        final_err = rows[-1][10]
        yaw_rmse_deg = math.degrees(math.sqrt(sq_yaw / n))
        final_yaw_err_deg = abs(rows[-1][11])
        duration = rows[-1][0]

        base = os.path.join(self.output_dir, self.config_name)

        csv_path = base + '_traj.csv'
        with open(csv_path, 'w') as f:
            w = csv.writer(f)
            w.writerow(['t', 'f_x', 'f_y', 'f_yaw', 'g_x', 'g_y', 'g_yaw',
                        'fa_x', 'fa_y', 'fa_yaw', 'pos_err', 'yaw_err_deg'])
            w.writerows(rows)

        summary_path = base + '_summary.txt'
        with open(summary_path, 'w') as f:
            f.write("Config: %s\n" % self.config_name)
            f.write("Amostras pareadas: %d\n" % n)
            f.write("Duracao: %.1f s\n" % duration)
            f.write("Comprimento da trajetoria (GT): %.2f m\n" % path_len)
            f.write("RMSE de posicao: %.4f m\n" % rmse)
            f.write("Erro medio de posicao: %.4f m\n" % mean_err)
            f.write("Erro maximo de posicao: %.4f m\n" % max_err)
            f.write("Erro final de posicao: %.4f m\n" % final_err)
            f.write("RMSE de orientacao: %.3f deg\n" % yaw_rmse_deg)
            f.write("Erro final de orientacao: %.3f deg\n" % final_yaw_err_deg)
            f.write("Alinhamento de origem: %s\n" % self.align_origin)

        rospy.loginfo("[metrics] %s | RMSE=%.3f m | final=%.3f m | yawRMSE=%.2f deg | n=%d",
                      self.config_name, rmse, final_err, yaw_rmse_deg, n)
        rospy.loginfo("[metrics] salvo: %s", csv_path)
        rospy.loginfo("[metrics] salvo: %s", summary_path)

        if self.make_plots:
            self._plots(base, rows)

    def _plots(self, base, rows):
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
        except Exception as e:
            rospy.logwarn("[metrics] matplotlib indisponivel, sem graficos: %s", e)
            return

        t = [r[0] for r in rows]
        gx = [r[4] for r in rows]; gy = [r[5] for r in rows]
        ax = [r[7] for r in rows]; ay = [r[8] for r in rows]
        pe = [r[10] for r in rows]; ye = [r[11] for r in rows]

        plt.figure()
        plt.plot(gx, gy, linewidth=2, label='Ground truth (/gt/odom)')
        plt.plot(ax, ay, linestyle='--', label='Filtrado (/odometry/filtered)')
        plt.scatter([gx[0]], [gy[0]], marker='o', zorder=5, label='inicio')
        plt.axis('equal'); plt.grid(True)
        plt.xlabel('x [m]'); plt.ylabel('y [m]')
        plt.title('Trajetoria - %s' % self.config_name)
        plt.legend()
        plt.savefig(base + '_trajectory.png', dpi=130, bbox_inches='tight')
        plt.close()

        plt.figure()
        plt.plot(t, pe)
        plt.grid(True); plt.xlabel('tempo [s]'); plt.ylabel('erro de posicao [m]')
        plt.title('Erro de posicao - %s' % self.config_name)
        plt.savefig(base + '_position_error.png', dpi=130, bbox_inches='tight')
        plt.close()

        plt.figure()
        plt.plot(t, ye)
        plt.grid(True); plt.xlabel('tempo [s]'); plt.ylabel('erro de orientacao [deg]')
        plt.title('Erro de orientacao - %s' % self.config_name)
        plt.savefig(base + '_orientation_error.png', dpi=130, bbox_inches='tight')
        plt.close()

        rospy.loginfo("[metrics] graficos salvos: %s_*.png", base)


if __name__ == '__main__':
    rospy.init_node('metrics_node')
    MetricsNode()
    rospy.spin()
