import numpy as np
import math as sx

#Wing parameters
b = 0.8
c = 0.2

#Airfoil characterastics
#cl = a0*(aoa - aoa0)
a0 = 5.75
aoa0 = 0
#cd = aa*aoa^2 + cc
aa = 1.25
cc = 0.0113

S = c*b
AR = b*b/S
n = 100

#Lifting Line Theory implementation
def Coeff(aoa):
    aoa = aoa*np.pi/180
    A = np.zeros([n,n])
    B = np.zeros([n,1])
    for i in range(0,n):
        f = (90*(i+1)/n)*np.pi/180
        u = 0.25*c*a0/b
        B[i,0] = u*(aoa - aoa0)*np.sin(f)
        for j in range(0,n):
            A[i,j] = np.sin((2*j+1)*f)*((2*j+1)*u+np.sin(f))
    X = np.linalg.inv(A)@B
    cl = float(X[0]*np.pi*AR)
    k = 0 
    for i in range(0,n):
        k = k + (2*i+1)*X[i]*X[i]/(X[0]*X[0])
    cdi = float(cl*cl*k/(np.pi*AR))
    def eps(y):
        phi = np.arccos(-2*y/b)
        ss = 0
        for i in range(0,n):
            ss = ss + (2*i + 1)*X[i]*np.sin((2*i + 1)*phi)
        ss = ss/np.sin(phi)
        return ss
    y = np.linspace(b/(4*n),b/2 - b/(4*n),n)
    aoa_sec = (aoa - eps(y))
    d_sec = (aa*aoa_sec*aoa_sec + cc)*c
    d = sum(d_sec)*b/(2*n)
    cdp = d/S
    cd = cdp + cdi
    cla = cl*S
    cda = cd*S
    return [cla, cda]

