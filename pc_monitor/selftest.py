# Tu kiem tra giao dien voi gia lap ESP32 (khong hien cua so), luu anh logs/test_giaodien.png.
# Chay: python selftest.py [--mode 4]  (--mode 4: gia lap STM32 o che do NN, giao dien phai hien "NN")
import os, sys, threading
sys.stdout.reconfigure(encoding="utf-8", errors="replace")
D = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, D)
os.chdir(D)

# ca giai ma status (spec nn-balance-policy C8): bit4-6 mode, fault 3 = NN; bit7 = 1 (gia) khong lam loi
from protocol import FAULT_NAMES, MODE_NAMES, decode_status
st = decode_status(0x01 | (3 << 1) | 0x08 | (4 << 4))
assert st == {"armed": True, "fault": 3, "auto_arm": True, "mode": 4}, st
assert MODE_NAMES[4] == "NN" and FAULT_NAMES[3] == "NN"
assert decode_status(0x80 | (3 << 4))["mode"] == 3
assert all(decode_status(m << 4)["mode"] == m for m in range(4))      # mode 0-3: byte nhu truoc
print("giai ma status: mode 4 / fault 3 / bit7 gia: OK")

MODE = int(sys.argv[sys.argv.index("--mode") + 1]) if "--mode" in sys.argv else 3   # python selftest.py --mode 4

import sim_esp32
threading.Thread(target=sim_esp32.main, args=(MODE,), daemon=True).start()

from pyqtgraph.Qt import QtWidgets, QtCore
import app

qa = QtWidgets.QApplication(sys.argv)
link = app.UdpLink()
link.start()
w = app.MainWindow(link, 10)
w.resize(1200, 760)
w.setAttribute(QtCore.Qt.WidgetAttribute.WA_DontShowOnScreen, True)
w.show()

def done():
    os.makedirs(os.path.join(D, "logs"), exist_ok=True)
    w.grab().save(os.path.join(D, "logs", "test_giaodien.png"))
    print("esp_ip:", link.esp_ip, "| khung:", link.n_frames, "| mat:", link.n_lost,
          "| loi CRC:", link.n_bad, "| RTT ms:", link.rtt_ms, "| toc do ve:", round(w.rate), "khung/s")
    txt = w.lbl_status.text()
    print("status:", txt.replace("\n", " || "))
    if MODE == 4 and "NN |" not in txt:
        print("LOI: giao dien khong hien che do NN")
        os._exit(1)
    qa.quit()

QtCore.QTimer.singleShot(6000, done)
qa.exec()
link.stop()
