"""Check demo semantics, stop timing, and archived outcomes using MuJoCo."""
from avoid import trial,passed,scenario,kinds
from avoid_web import archive,arguments
import numpy as np

data=archive()
assert len(data)==40*len(kinds)
for i in range(0,len(data),40):
    c=data[i]
    assert c['kind']==kinds[i//40]
    a=trial(c,[0,1])
    np.testing.assert_allclose(a,c['results'],rtol=1e-6,atol=1e-7)
for t in (0,.8,1.2,2.76,4.4,8.7):
    c=scenario('box',48025)
    c['manual']=t
    a=trial(c,[1])[0]
    assert a[5]==6 and abs(a[6]-t)<.0021 and passed(c,a)
for q in ('i=-1&steer=0&stop=42','i=1&steer=4&stop=0','i=0&steer=1&stop=600'):
    try:arguments(q)
    except ValueError:pass
    else:raise AssertionError(q)
print('OK: twelve replay pairs, six stop times and request bounds.')
