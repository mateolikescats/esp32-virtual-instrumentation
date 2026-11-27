"""Genera emisor.asc y fotodetector.asc (LTspice) para el preinforme."""
AM = "V=1.65+0.4*(1+0.5*cos(2*pi*70*time))*sin(2*pi*1k*time)"

def sym(name, x, y, rot, inst, value=None, extra=()):
    s = [f"SYMBOL {name} {x} {y} {rot}", f"SYMATTR InstName {inst}"]
    if value is not None:
        s.append(f"SYMATTR Value {value}")
    s += list(extra)
    return s

def wire(*pts):
    return [f"WIRE {a[0]} {a[1]} {b[0]} {b[1]}" for a, b in zip(pts, pts[1:])]

def flag(x, y, n):
    return [f"FLAG {x} {y} {n}"]

def emisor():
    L = []
    # Fuentes
    L += sym("voltage", -160, 0, "R0", "V1", "5")
    L += flag(-160, 16, "VCC") + flag(-160, 96, "0")
    L += sym("voltage", -160, 160, "R0", "V2", "3.3")
    L += flag(-160, 176, "VDD") + flag(-160, 256, "0")
    # DAC del ESP32 (senal AM con offset)
    L += sym("bv", 0, 160, "R0", "B1", AM)
    L += flag(0, 256, "0") + flag(0, 176, "DAC")
    # Capacitor de entrada 10 uF (+ hacia la base)
    L += sym("polcap", 160, 160, "R90", "C1", "10u")
    L += wire((0, 176), (96, 176))
    # Divisor de polarizacion
    L += sym("res", 144, 32, "R0", "R1", "2.2k")
    L += wire((160, 48), (160, 0), (304, 0)) + flag(160, 0, "VCC")
    L += wire((160, 128), (160, 176))
    L += sym("res", 144, 192, "R0", "R2", "1.8k")
    L += wire((160, 176), (160, 208)) + flag(160, 288, "0")
    # Transistor conversor V-I
    L += sym("npn", 240, 128, "R0", "Q1", "2N3904")
    L += wire((160, 176), (240, 176)) + flag(160, 176, "B")
    L += sym("res", 288, 240, "R0", "R3", "150")
    L += wire((304, 224), (304, 256)) + flag(304, 336, "0") + flag(304, 224, "E")
    # LED IR de 5 mm (anodo a VCC, catodo al colector de Q1)
    L += sym("diode", 288, 32, "R0", "D1", "LEDIR")
    L += wire((304, 0), (304, 32)) + wire((304, 96), (304, 128))
    # Enlace optico: fotocorriente de base proporcional a I_F / d^2
    L += sym("bi", 400, -64, "R0", "B2", "I=I(D1)*S*ke/(d*d)/BFpt")
    L += flag(400, -64, "VCC") + wire((400, 16), (432, 16)) + flag(432, 16, "BPT")
    # Fototransistor LTR-3208E: C(496,-32) B(432,16) E(496,64)
    L += sym("npn", 432, -32, "R0", "Q2", "LTR3208E")
    L += flag(496, -32, "VCC")
    # Resistencia de emisor del fototransistor
    L += sym("res", 544, 64, "R0", "R4", "680")
    L += wire((496, 64), (560, 64), (560, 80)) + flag(560, 160, "0") + flag(560, 64, "PE")
    return L

def receptor():
    L = []
    # C2 acople 1 uF (+ hacia PE)
    L += sym("polcap", 624, 80, "R270", "C2", "1u")
    L += wire((560, 64), (624, 64))
    L += wire((688, 64), (768, 64)) + flag(688, 64, "INP")
    # Polarizacion a 1.32 V
    L += sym("res", 672, -64, "R0", "R5", "150k")
    L += flag(688, -48, "VDD") + wire((688, 32), (688, 64))
    L += sym("res", 672, 80, "R0", "R6", "100k")
    L += wire((688, 64), (688, 96)) + flag(688, 176, "0")
    # Amplificador no inversor (LM358P, mitad A) alimentado a 5 V
    L += sym(r"OpAmps\opamp2", 800, -16, "R0", "U2", "LM358")
    L += flag(800, 16, "VCC") + flag(800, 80, "0")
    L += sym("res", 848, -48, "R90", "RF", "4.7k")
    L += wire((768, 32), (752, 32), (752, -32))
    L += wire((832, -32), (832, 48))
    L += sym("res", 736, -176, "R0", "RG", "10k")
    L += wire((752, -80), (752, -32))
    L += sym("polcap", 768, -160, "R180", "CG", "10u")
    L += flag(752, -224, "0")
    # Filtro antialias RC
    L += wire((832, 48), (880, 48))
    L += sym("res", 976, 32, "R90", "RAA", "3.3k")
    L += sym("cap", 1024, 48, "R0", "CAA", "10n")
    L += wire((960, 48), (1040, 48), (1088, 48), (1088, 80), (1120, 80))
    L += flag(1040, 112, "0") + flag(832, 48, "OUTA")
    # Resistor de carga (pull-down) a la salida de U2A
    L += sym("res", 864, 64, "R0", "RPD", "2.2k")
    L += wire((880, 48), (880, 80)) + flag(880, 160, "0")
    # Seguidor (mitad B del LM358P) + resistor de proteccion hacia el ADC del ESP32
    L += sym(r"OpAmps\opamp2", 1152, 0, "R0", "U3", "LM358")
    L += flag(1152, 32, "VCC") + flag(1152, 96, "0")
    L += wire((1120, 48), (1120, 0), (1200, 0), (1200, 64))
    L += wire((1184, 64), (1200, 64), (1248, 64)) + flag(1200, 64, "BUF")
    L += sym("res", 1344, 48, "R90", "RS", "1k")
    L += flag(1328, 64, "ADC")
    return L

def texts(lines, x=-160, y=400):
    return [f"TEXT {x} {y + 32*i} Left 2 !{t}" if not t.startswith(";")
            else f"TEXT {x} {y + 32*i} Left 2 {t}" for i, t in enumerate(lines)]

def write(fn, body, directives):
    head = ["Version 4", "SHEET 1 1500 700"]
    wires = [l for l in body if l.startswith("WIRE")]
    flags = [l for l in body if l.startswith("FLAG")]
    rest = [l for l in body if not (l.startswith("WIRE") or l.startswith("FLAG"))]
    with open(fn, "w", newline="\r\n") as f:
        f.write("\n".join(head + wires + flags + rest + directives) + "\n")

write("emisor.asc", emisor(), texts([
    "; Emisor: DAC ESP32 (AM, fc=1 kHz, fm=70 Hz, m=0.5) -> C1 -> 2N3904 (V->I) -> LED IR 5 mm",
    ".param S=2 ke=1 d=3 BFpt=400",
    "; S: sensibilidad LTR-3208E [mA/(mW/cm2)], ke: intensidad del LED [mW/sr por mA], d: distancia [cm]",
    ".model LEDIR D(Is=2.9p N=2 Rs=1.46 Cjo=20p)",
    ".model LTR3208E NPN(Is=1e-14 BF=400 Vaf=100 Ikf=100m Cjc=10p Cje=10p Tf=5n)",
    ".tran 0 200m 0 5u",
    ".meas tran IFmax MAX Ic(Q1) FROM 100m TO 200m",
    ".meas tran IFmin MIN Ic(Q1) FROM 100m TO 200m",
    ".meas tran IFavg AVG Ic(Q1) FROM 100m TO 200m",
]))
write("fotodetector.asc", emisor() + receptor(), texts([
    "; Enlace completo: emisor + LED IR + fototransistor LTR-3208E + acondicionamiento (LM358P) hacia ADC ESP32",
    ".param S=2 ke=1 d=3 BFpt=400",
    "; S: sensibilidad LTR-3208E [mA/(mW/cm2)], ke: intensidad del LED [mW/sr por mA], d: distancia [cm]",
    ".model LEDIR D(Is=2.9p N=2 Rs=1.46 Cjo=20p)",
    ".model LTR3208E NPN(Is=1e-14 BF=400 Vaf=100 Ikf=100m Cjc=10p Cje=10p Tf=5n)",
    ".include LM358.lib",
    ".tran 0 200m 0 5u",
    ".meas tran IFmax MAX Ic(Q1) FROM 100m TO 200m",
    ".meas tran IFmin MIN Ic(Q1) FROM 100m TO 200m",
    ".meas tran VPEmax MAX V(pe) FROM 100m TO 200m",
    ".meas tran VPEmin MIN V(pe) FROM 100m TO 200m",
    ".meas tran VADCmax MAX V(adc) FROM 100m TO 200m",
    ".meas tran VADCmin MIN V(adc) FROM 100m TO 200m",
    ".meas tran VADCavg AVG V(adc) FROM 100m TO 200m",
]))
