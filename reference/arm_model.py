"""AI-assisted offline geometry reference. Never commands hardware.
Coordinates in mm relative to shoulder, z upward, radial reach nonnegative.
Target is J4, not fingertip. Angles in degrees relative to horizontal,
positive elbow bend. No CAD zero calibration, collision or travel validation.
Run python arm_model.py [x y z] with Python 3.9+.
"""
from math import atan2, acos, cos, sin, hypot, degrees, radians, dist, isfinite
import sys

A, B = 130, 120

def inverse(x, y, z):
    if not all(map(isfinite, (x,y,z))):
        raise ValueError("nonfinite input")
    r = hypot(x,y)
    d = hypot(r,z)
    if not abs(A-B) <= d <= A+B:
        raise ValueError("outside geometric reach")
    if r == 0:
        raise ValueError("base yaw underdetermined")
    c = (d*d-A*A-B*B)/(2*A*B)
    elbow = acos(max(-1,min(1,c)))
    shoulder = atan2(z,r) - atan2(B*sin(elbow),A+B*cos(elbow))
    return tuple(map(degrees,(atan2(y,x),shoulder,elbow)))

def forward(yaw, shoulder, elbow):
    b,s,e = map(radians,(yaw,shoulder,elbow))
    r = A*cos(s)+B*cos(s+e)
    return r*cos(b),r*sin(b),A*sin(s)+B*sin(s+e)

def encode(deg, fractional_bits=7):
    value = round(deg*(1<<fractional_bits))
    if not -32768 <= value <= 32767:
        raise OverflowError("outside signed 16-bit range")
    return value

def test():
    assert dist(inverse(130,0,120),(0,0,90)) < 1e-8
    assert encode(150)==19200
    try: encode(150,8)
    except OverflowError: pass
    else: raise AssertionError("unreported overflow")
    for p in [(251,0,0),(9,0,0),(0,0,100),(float("nan"),0,0)]:
        try: inverse(*p)
        except ValueError: continue
        raise AssertionError(p)
    count=0
    worst=0
    for x in range(-250,251,10):
        for y in range(-250,251,10):
            for z in range(-250,251,10):
                if x*x+y*y==0 or not 100 <= x*x+y*y+z*z <= 62500: continue
                p=(x,y,z)
                angles=inverse(*p)
                assert dist(forward(*angles),p)<1e-6
                rounded=[encode(a)/128 for a in angles]
                worst=max(worst,dist(forward(*rounded),p))
                count+=1
    print(f"{count} geometry round trips passed. Max sampled error after angle rounding: {worst:.6f} mm")

if __name__ == "__main__":
    test()
    p=tuple(map(float,sys.argv[1:])) if len(sys.argv)>1 else (100,0,100)
    q=inverse(*p)
    print("Target",p,"angles",q,"reconstructed",forward(*q))
    print("Old preset (0,0,90) gives",forward(0,0,90))
