from sympy import pi

d90 = pi/2

nDOF = 6
dh_base     = [0,   0,  0]
dh_theta    = [0,       -d90,   0,      0,          0,      0]
dh_alpha    = [0,       -d90,   0,      -d90,       d90,    -d90]
dh_a        = [0,       0.35,   1.25,   -0.054,     0,      0]
dh_d        = [0.75,    0,      0,      1.5,        0,      0]
dh_tcp      = [0,   0,  0.303]


#base_link = 0.10314916202 * 5
#link1 = 0.12941763737 * 5
#link2 = 0.12941763737 * 5
#link3 = 0.05945583202 * 5
#tool_link = 0.112 * 5
#
#nDOF = 5
#dh_base     = [0, 0, base_link]
#dh_theta    = [0, -d90, 0, -d90, 0]
#dh_alpha    = [0, -d90, 0, 0, -d90]
#dh_a        = [0, 0, link1, link2, 0]
#dh_d        = [0, 0, 0, 0, 0]
#dh_tcp      = [0,   0,  link3 + tool_link]

#nDOF = 3
#dh_base     = [0,       0,      0]
#dh_theta    = [0,       -d90,   0]
#dh_alpha    = [0,       -d90,   0]
#dh_a        = [0,       0.5,    1,25]
#dh_d        = [0,       0,      0]
#dh_tcp      = [0,       0,      0.25]
