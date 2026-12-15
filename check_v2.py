import math
import full_feeder_v2 as F
SM = F.SM
S = SM
servo = S.box(S.HX-6.1, S.HX+6.1, S.BR_OUT-6.8, S.BR_OUT+15.9, S.HZ-S.SERVO_OFF-11.4, S.HZ-S.SERVO_OFF+11.4)
servo += S.box(S.HX-16.2, S.HX+16.2, S.BR_OUT, S.BR_OUT+2.5, S.HZ-S.SERVO_OFF-6.1, S.HZ-S.SERVO_OFF+6.1).rotate((0,0,0)) if False else S.box(S.HX-6.1, S.HX+6.1, S.BR_OUT, S.BR_OUT+2.5, S.HZ-S.SERVO_OFF-16.2, S.HZ-S.SERVO_OFF+16.2)
fixed = {"base": F.base, "hopper": F.hopper_asm, "cradle": F.cradle, "clip": F.clip, "flap": F.flap}
module = {"housing": SM.housing, "bracket": SM.bracket, "servo(approx)": servo, "coupler": SM.coupler,
          "shelf": SM.shelf, "key_shaft": SM.key_shaft}
for a, ma in fixed.items():
    for b, mb in module.items():
        v = (ma ^ mb).volume()
        g = ma.min_gap(mb, 15)
        print(f"{a:7s} x {b:14s} overlap {v:8.2f}  gap {g:5.2f}")
print("base x hopper overlap", round((F.base ^ F.hopper_asm).volume(), 2))
# tilted shelf vs hopper spigot (lip)
for t in (-3, 0, 10, 18, 22):
    print("tilt", t, "shelf-hopper gap", round(SM.rotY(SM.shelf, t).min_gap(F.hopper_asm, 30), 2),
          " shelf-base gap", round(SM.rotY(SM.shelf, t).min_gap(F.base, 30), 2))
# button (22 mm, body about 30 mm deep behind the wall + nut 30 mm across) vs module
btn = F.cyl(32, 15.0).rotate((-90,0,0)).translate((F.BUTTON_X, F.BODY/2-3-32, F.BUTTON_Z))
for b, mb in module.items():
    print("button zone x", b, round(btn.min_gap(mb, 20), 2))
# spigot fit in the duct
print("spigot-housing gap", round(F.hopper_asm.min_gap(SM.housing, 5), 2))
print("volume of hopper interior (L):", round(F.kibble.volume()/1e6 - (F.kibble ^ F.box(-200,200,-200,200,F.Z0+F.HOP_H-12, 1000)).volume()/1e6, 2))
