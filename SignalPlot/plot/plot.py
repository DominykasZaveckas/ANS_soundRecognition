import struct, collections
import serial, numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation

PORT    = "COM3"
FRAME   = 512
PKT     = 2 + FRAME * 2          # garso kadras: AA 55 + duomenys
DBG_LEN = 2 + 4 + 4 + 1          # debug paketas: AA 56 + float + float + uint8
SHOW    = 3200                   # 0,2 s esant 16 kHz
FS      = 16000
HIST    = 100                    # 10 s debug istorijos (100 ms žingsnis)

ser = serial.Serial(PORT, 115200, timeout=0.01)
buf = bytearray()
ch0 = np.full(SHOW, 2048.0)
ch1 = np.full(SHOW, 2048.0)
rms_h = collections.deque([0.0] * HIST, maxlen=HIST)
thr_h = collections.deque([0.0] * HIST, maxlen=HIST)
speech = 0

def read_packets():
    global ch0, ch1, speech
    buf.extend(ser.read(8192))
    while len(buf) >= 2:
        if buf[0] == 0xAA and buf[1] == 0x55:            # garso kadras
            if len(buf) < PKT:
                return
            data = np.frombuffer(bytes(buf[2:PKT]), dtype="<u2")
            del buf[:PKT]
            ch0 = np.concatenate((ch0, data[0::2]))[-SHOW:]
            ch1 = np.concatenate((ch1, data[1::2]))[-SHOW:]
        elif buf[0] == 0xAA and buf[1] == 0x56:          # debug paketas
            if len(buf) < DBG_LEN:
                return
            rms, thr, sp = struct.unpack_from("<ffB", buf, 2)
            del buf[:DBG_LEN]
            rms_h.append(rms)
            thr_h.append(thr)
            speech = sp
        else:                                            # nesinchronizuota: ieškome kitos antraštės
            j = buf.find(b"\xAA", 1)
            if j < 0:
                del buf[:-1]
                return
            del buf[:j]

t  = np.arange(SHOW) / FS * 1000
th = np.arange(HIST) * 0.1

fig, (a0, a1, a2) = plt.subplots(3, 1, figsize=(9, 8))
l0, = a0.plot(t, ch0, color="tab:blue"); a0.set_title("IN0 (PA0, Audio_IN_2)")
l1, = a1.plot(t, ch1, color="tab:red");  a1.set_title("IN1 (PA1, Audio_IN_1)")
for a in (a0, a1):
    a.set_ylim(0, 4095); a.set_ylabel("ADC"); a.grid(True)
a1.set_xlabel("laikas, ms")

lr, = a2.plot(th, list(rms_h), label="rms", color="tab:green")
lt, = a2.plot(th, list(thr_h), label="slenkstis", color="tab:orange", linestyle="--")
a2.set_xlabel("laikas, s (paskutinės 10 s)")
a2.set_ylabel("VAD")
a2.legend(loc="upper left")
a2.grid(True)
fig.tight_layout()

def update(_):
    read_packets()
    l0.set_ydata(ch0)
    l1.set_ydata(ch1)
    lr.set_ydata(list(rms_h))
    lt.set_ydata(list(thr_h))
    top = max(max(rms_h), max(thr_h), 10) * 1.2
    a2.set_ylim(0, top)
    a2.set_title("KALBA APTIKTA (potenciometras 10k)" if speech
                 else "tyla (potenciometras 100k)",
                 color="tab:red" if speech else "black")
    return l0, l1, lr, lt

ani = animation.FuncAnimation(fig, update, interval=40, blit=False, cache_frame_data=False)
plt.show()