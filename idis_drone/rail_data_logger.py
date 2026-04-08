#!/usr/bin/env python3
"""
Rail Follower — Veri Kaydedici & Görselleştirici
-------------------------------------------------
CsvWriter  : rail_follower_lqr.py tarafından import edilir, CSV yazar.
RailPlotter: python3 rail_data_logger.py --file <csv> ile grafik çizer.

Kullanım:
  python3 rail_data_logger.py --file ~/rail_log_20260408_123000.csv
  python3 rail_data_logger.py --file ~/rail_log.csv --save-png ~/grafik.png
"""

import argparse
import csv
import os
import time

# ─────────────────────────────────────────────
# KAYIT
# ─────────────────────────────────────────────

class CsvWriter:
    """
    CSV dosyasına veri satırı ekler.
    rail_follower_lqr.py tarafından kullanılır.
    """

    COLUMNS = [
        "timestamp_s",
        "raw_ey", "raw_epsi",       # ham hata sinyalleri
        "cmd_vy", "cmd_wz",         # LQR kontrol komutları
        "act_vx", "act_vy", "act_yaw_rate",  # dronun gerçek hızı (body frame)
    ]

    def __init__(self, filepath: str):
        os.makedirs(os.path.dirname(os.path.abspath(filepath)), exist_ok=True)
        self._file = open(filepath, "w", newline="")
        self._writer = csv.DictWriter(self._file, fieldnames=self.COLUMNS)
        self._writer.writeheader()
        self._t0 = time.time()
        print(f"[CsvWriter] Kayıt başladı → {filepath}")

    def write(self, raw_ey: float, raw_epsi: float,
              cmd_vy: float, cmd_wz: float,
              act_vx: float = 0.0, act_vy: float = 0.0,
              act_yaw_rate: float = 0.0) -> None:
        self._writer.writerow({
            "timestamp_s":    round(time.time() - self._t0, 4),
            "raw_ey":         round(raw_ey,       6),
            "raw_epsi":       round(raw_epsi,     6),
            "cmd_vy":         round(cmd_vy,       6),
            "cmd_wz":         round(cmd_wz,       6),
            "act_vx":         round(act_vx,       6),
            "act_vy":         round(act_vy,       6),
            "act_yaw_rate":   round(act_yaw_rate, 6),
        })
        self._file.flush()

    def close(self):
        self._file.close()
        print("[CsvWriter] Kayıt tamamlandı.")


# ─────────────────────────────────────────────
# GÖRSELLEŞTİRME
# ─────────────────────────────────────────────

class CsvReader:
    """CSV dosyasını okuyup sütun listelerine dönüştürür."""

    def __init__(self, filepath: str):
        self.data: dict[str, list[float]] = {}
        with open(filepath, newline="") as f:
            reader = csv.DictReader(f)
            for col in reader.fieldnames:
                self.data[col] = []
            for row in reader:
                for col in reader.fieldnames:
                    self.data[col].append(float(row[col]))

    def __getitem__(self, key: str) -> list[float]:
        return self.data[key]


class RailPlotter:
    """
    Kaydedilen CSV'yi 3 alt grafik olarak çizer:
      1. Yanal hata (ey)
      2. Yaw hatası (epsi)
      3. Kontrol komutları (vy, wz)
    """

    def __init__(self, filepath: str):
        self._filepath = filepath
        self._data = CsvReader(filepath)

    # ── Özet istatistik ──────────────────────────────────────────────────
    def summary(self) -> None:
        import numpy as np
        d = self._data
        duration = d["timestamp_s"][-1] if d["timestamp_s"] else 0
        n = len(d["timestamp_s"])
        print(f"\n{'─'*50}")
        print(f"  Dosya          : {os.path.basename(self._filepath)}")
        print(f"  Kayıt süresi   : {duration:.2f} s   ({n} örnek)")
        for col in ["raw_ey", "raw_epsi", "cmd_vy", "cmd_wz", "act_vx", "act_vy", "act_yaw_rate"]:
            arr = np.array(d[col])
            print(f"\n  [{col}]")
            print(f"    Ort : {arr.mean():+.4f}   Std: {arr.std():.4f}")
            print(f"    Min : {arr.min():+.4f}   Max: {arr.max():+.4f}")
        print(f"{'─'*50}\n")

    # ── Grafik ───────────────────────────────────────────────────────────
    def plot(self, save_png: str | None = None) -> None:
        import matplotlib.pyplot as plt
        import matplotlib.gridspec as gridspec

        d = self._data
        t = d["timestamp_s"]

        fig = plt.figure(figsize=(12, 12))
        fig.suptitle(
            f"Rail Follower LQR — Veri Kaydı\n{os.path.basename(self._filepath)}",
            fontsize=13, fontweight="bold",
        )
        gs = gridspec.GridSpec(4, 1, hspace=0.5)

        # ── 1. Yanal hata ────────────────────────────────────────────────
        ax1 = fig.add_subplot(gs[0])
        ax1.plot(t, d["raw_ey"], color="#1f77b4", linewidth=1.2, label="ey (m)")
        ax1.axhline(0, color="gray", linewidth=0.7, linestyle="--")
        ax1.set_ylabel("Yanal Hata (m)")
        ax1.set_title("Yanal Hata — eᵧ")
        ax1.legend(loc="upper right", fontsize=8)
        ax1.grid(True, alpha=0.4)

        # ── 2. Yaw hatası ─────────────────────────────────────────────────
        ax2 = fig.add_subplot(gs[1])
        ax2.plot(t, d["raw_epsi"], color="#ff7f0e", linewidth=1.2, label="epsi (rad)")
        ax2.axhline(0, color="gray", linewidth=0.7, linestyle="--")
        ax2.set_ylabel("Yaw Hatası (rad)")
        ax2.set_title("Yaw Hata Açısı — ε")
        ax2.legend(loc="upper right", fontsize=8)
        ax2.grid(True, alpha=0.4)

        # ── 3. Kontrol komutları ──────────────────────────────────────────
        ax3 = fig.add_subplot(gs[2])
        ax3.plot(t, d["cmd_vy"], color="#2ca02c", linewidth=1.2, label="cmd_vy (m/s)")
        ax3.plot(t, d["cmd_wz"], color="#d62728", linewidth=1.2,
                 linestyle="--", label="cmd_wz (rad/s)")
        ax3.axhline(0, color="gray", linewidth=0.7, linestyle="--")
        ax3.set_ylabel("Komut")
        ax3.set_title("LQR Kontrol Komutları")
        ax3.legend(loc="upper right", fontsize=8)
        ax3.grid(True, alpha=0.4)

        # ── 4. Gerçek hız (body frame) ────────────────────────────────────
        ax4 = fig.add_subplot(gs[3])
        ax4.plot(t, d["act_vx"], color="#9467bd", linewidth=1.2, label="vx — ileri (m/s)")
        ax4.plot(t, d["act_vy"], color="#8c564b", linewidth=1.2,
                 linestyle="--", label="vy — yanal (m/s)")
        ax4.plot(t, d["act_yaw_rate"], color="#7f7f7f", linewidth=1.0,
                 linestyle=":", label="yaw_rate (rad/s)")
        ax4.axhline(0, color="gray", linewidth=0.7, linestyle="--")
        ax4.set_xlabel("Zaman (s)")
        ax4.set_ylabel("Hız")
        ax4.set_title("Gerçek Hız — velocity_body")
        ax4.legend(loc="upper right", fontsize=8)
        ax4.grid(True, alpha=0.4)

        plt.tight_layout()

        if save_png:
            plt.savefig(save_png, dpi=150, bbox_inches="tight")
            print(f"Grafik kaydedildi → {save_png}")

        plt.show()


# ─────────────────────────────────────────────
# GİRİŞ NOKTASI  (python3 rail_data_logger.py)
# ─────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(
        description="Rail follower CSV görselleştirici"
    )
    parser.add_argument(
        "--file", required=True,
        help="Görselleştirilecek CSV dosyası yolu",
    )
    parser.add_argument(
        "--save-png", default=None,
        help="Grafikleri PNG olarak kaydet (opsiyonel)",
    )
    args = parser.parse_args()

    plotter = RailPlotter(args.file)
    plotter.summary()
    plotter.plot(save_png=args.save_png)


if __name__ == "__main__":
    main()
