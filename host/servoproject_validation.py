"""Host numerical gates for the full source profile, before device I/O.

The original a29ba4d C validator is retained in fixtures. Arithmetic rounds to
binary32; exp/log/sqrt use a two-neighbor binary32 envelope around host libm.
This is conservative domain checking, not bit-identical ARM math or proof of
closed-loop stability. The selected ARM fixture tests the decision boundaries.
Live input-dependent checks still belong to the running controller.
"""
import math
import struct


def _f32(value):
    try:
        result=struct.unpack('<f',struct.pack('<f',value))[0]
    except (OverflowError,struct.error) as error:
        raise ValueError('Source profile arithmetic exceeds finite binary32.') from error
    if not math.isfinite(result):
        raise ValueError('Source profile arithmetic is nonfinite.')
    return result


def _neighbor(value,direction):
    bits=struct.unpack('<I',struct.pack('<f',value))[0]
    if value==0:bits=1 if direction>0 else 0x80000001
    else:bits+=1 if (value>0)==(direction>0) else -1
    return _f32(struct.unpack('<f',struct.pack('<I',bits))[0])


class _Range:
    def __init__(self,low,high=None):
        self.low=_f32(low);self.high=_f32(low if high is None else high)

    @staticmethod
    def of(value):return value if isinstance(value,_Range) else _Range(value)

    def __add__(self,other):
        other=self.of(other);return _Range(self.low+other.low,self.high+other.high)

    __radd__=__add__

    def __neg__(self):return _Range(-self.high,-self.low)
    def __sub__(self,other):return self+-self.of(other)
    def __rsub__(self,other):return self.of(other)+-self

    def __mul__(self,other):
        other=self.of(other)
        values=[left*right for left in (self.low,self.high) for right in (other.low,other.high)]
        return _Range(min(values),max(values))

    __rmul__=__mul__

    def __truediv__(self,other):
        other=self.of(other)
        if other.low<=0<=other.high:raise ValueError('Source profile division domain includes zero.')
        values=[left/right for left in (self.low,self.high) for right in (other.low,other.high)]
        return _Range(min(values),max(values))

    def __rtruediv__(self,other):return self.of(other)/self

    def libm(self,name):
        try:
            low=_f32(getattr(math,name)(self.low));high=_f32(getattr(math,name)(self.high))
        except (ValueError,OverflowError) as error:
            raise ValueError('Source profile '+name+' domain is invalid.') from error
        for _ in range(2):low=_neighbor(low,-1);high=_neighbor(high,1)
        if name in ('exp','sqrt'):low=max(0,low)
        return _Range(low,high)

    def minimum(self,value):return _Range(min(self.low,value),min(self.high,value))

    def rounded(self):
        def away(value):return math.copysign(math.floor(abs(value)+.5),value)
        return _Range(away(self.low),away(self.high))

    def require(self,low,high,name):
        if self.low<low or self.high>high:
            raise ValueError(name+' exceeds its source domain or is too close to a rounding boundary.')


def validate_decoded(p):
    """Check the original full static gates and initial source gain domains."""
    plant=p['plant'];g=p['initial_gains']
    dt,a,b=plant['a'][1],plant['a'][4],plant['b'][1]
    if not (dt>0 and 0<a<=1 and b>0 and p['maximum_velocity']>0 and p['output_scaling']!=0
            and g['inertia']>=1 and g['velocity_speed'] and g['filter_speed']):
        raise ValueError('Invalid source model, scaling or initial gain domain.')
    _f32(1/b)
    damping=_f32(_f32(1-a)/dt)
    period=_Range(dt) if damping<=_f32(.01) else -_Range(a).libm('log')/damping
    ((period/_f32(.0002)).rounded()*200).require(200,16000,'Source control period')
    if abs(p['output_scaling'])>_f32(_f32(2**31-1)/_f32(589824*512)):
        raise ValueError('Output scaling exceeds complementary-filter fixed-point bounds.')
    pwm=p['pwm']
    if pwm[0]:raise ValueError('PWM lookup must start at zero.')
    if any(right<left for left,right in zip(pwm,pwm[1:])):
        raise ValueError('PWM lookup must be monotonic for the physical-cap search.')
    stall=_f32(p['stall_current']*512);emf=_f32(p['back_emf']*262144)
    if not (1<=stall<2**31 and -2**31<emf<2**31):
        raise ValueError('Current model exceeds its fixed-point conversion domain.')
    stall_fixed=int(stall)
    reference=65536+max(map(abs,p['force']))+max(map(abs,p['friction']))+(32768 if p['flags']&1 else 0)
    if stall_fixed>(2**31-1)//1023 or 262144//stall_fixed>(2**31-1)//reference:
        raise ValueError('Current model and compensation exceed signed product bounds.')
    # Preserve the original full uint16 observer-polynomial overflow check.
    bounds=[]
    for row in range(3):
        value=0
        for coefficient in plant['poly_k'][row*7:row*7+7]:
            value=_f32(_f32(value*65535)+abs(coefficient))
        bounds.append(value)
    for row in range(3):
        total=0
        for col in range(3):
            total=_f32(total+_f32(bounds[col]*abs(plant['a_inverse'][row*3+col])))
    # Original calculateAndUpdateLVector and qualify, including /b then *b.
    dt,a,b,inertia=map(_Range,(dt,a,b,g['inertia']))
    pole=(-dt*g['velocity_speed']).libm('exp').minimum(a.low)
    radicand=inertia*(inertia-1)*(1-pole)*(a-pole)
    if radicand.low<0:raise ValueError('Velocity pole does not have a valid source square root.')
    l1=inertia*(a-2*pole+1)+2*radicand.libm('sqrt')
    l2=(l1*l1/inertia+(a-1)*(inertia*(a-1)-2*l1))/4/b
    l1=l1/b
    (10*l2).minimum(_f32(.1))
    (1-(-dt*g['position_speed']).libm('exp'))/dt
    margin=_Range(.5)*(a-b*l1/inertia+1)
    if margin.low<=0:raise ValueError('Initial source observer pole is outside the logarithm domain.')
    requested=(-margin.libm('log')/dt*g['filter_speed']/g['velocity_speed']).rounded()
    requested.require(0,65535,'Initial observer filter rate')
    # Backlash filter conversion occurs before its clamp in original source.
    ((1-period*g['outer_speed'])*512).require(-2**31,2**31-128,'Backlash filter coefficient')
