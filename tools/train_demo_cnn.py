"""
tools/train_demo_cnn.py — train the demo thermal-patch CNN (person vs rock/pipe/speckle/noise) in pure numpy and ship it as a SIGNED .swai package.
    python tools/train_demo_cnn.py            -> models/thermal_person_cnn.swai.json  (+ prints held-out accuracy)
Template for customers: replace synthetic_thermal_patches() by your labelled patches, keep the rest.
"""
import os, sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import numpy as np
import custom_ai as C
from crypto_identity import DroneIdentity
from hw.cnn import TinyCNN, synthetic_thermal_patches


def build(vendor='swarmos-vendor', customer='demo', use_case='search_rescue', seed=0):
    Xtr, ytr = synthetic_thermal_patches(1200, 16, seed=seed + 1)
    Xte, yte = synthetic_thermal_patches(600, 16, seed=seed + 2)
    net = TinyCNN(6, 12, 2, seed=seed)
    net.fit(Xtr, ytr, epochs=25, seed=seed)
    acc = float((net.forward(Xte).argmax(1) == yte).mean())
    ident = DroneIdentity(vendor)
    man = C.ModelManifest(model_id='thermal_person_cnn', version='1.0', vendor=vendor, customer=customer, use_case=use_case, runner='cnn',
                          ram_mb=1.0, mflops=net.mflops(), inputs=['thermal_patch_16x16'], outputs=['person'])
    pkg = C.AIPackage.create(man, net.to_blob(), ident)
    return pkg, ident, acc


if __name__ == '__main__':
    pkg, ident, acc = build()
    out = os.path.join(ROOT, 'models', 'thermal_person_cnn.swai.json')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    open(out, 'w').write(C.package_to_json(pkg))
    open(os.path.join(ROOT, 'models', 'demo_vendor_public_key.hex'), 'w').write((ident.public_key.hex() if isinstance(ident.public_key, bytes) else str(ident.public_key)) + '\n')
    print(f"held-out accuracy {acc:.3f} | {pkg.manifest.mflops} MFLOPs | wrote {out} | vendor public key {ident.public_key.hex() if isinstance(ident.public_key, bytes) else ident.public_key}")
