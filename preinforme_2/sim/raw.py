"""Lector de archivos .raw ASCII de LTspice."""
import numpy as np

def read_raw(path):
    s = open(path, 'rb').read()
    s = s.decode('utf-16-le') if s[1:2] == b'\x00' else s.decode('utf-8', 'replace')
    lines = s.splitlines(); i = 0
    while True:
        L = lines[i]
        if L.startswith('No. Variables:'): nv = int(L.split(':')[1])
        if L.startswith('No. Points:'): npt = int(L.split(':')[1])
        if L.startswith('Variables:'):
            names = [lines[i+1+k].split('\t')[2] for k in range(nv)]; i += nv
        if L.startswith('Values:'): i += 1; break
        i += 1
    toks = ' '.join(lines[i:]).split()
    data = np.empty((npt, nv)); p = 0
    for n in range(npt):
        p += 1
        for k in range(nv):
            data[n, k] = float(toks[p].split(',')[0]); p += 1
    return {nm: data[:, k] for k, nm in enumerate(names)}
