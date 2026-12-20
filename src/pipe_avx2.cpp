#include "kinetra/pipe.hpp"
#include <immintrin.h>

namespace kinetra {
namespace {

struct Vec4 {
    __m256d value;
    Vec4(__m256d x):value(x) {}
    Vec4(double x):value(_mm256_set1_pd(x)) {}
    Vec4 operator+(Vec4 b) const { return _mm256_add_pd(value,b.value); }
    Vec4 operator-(Vec4 b) const { return _mm256_sub_pd(value,b.value); }
    Vec4 operator*(Vec4 b) const { return _mm256_mul_pd(value,b.value); }
    Vec4 operator/(Vec4 b) const { return _mm256_div_pd(value,b.value); }
};

struct Columns { Vec4 rho,u,p,fresh; };

Columns transpose(__m256d a,__m256d b,__m256d c,__m256d d) {
    const auto lo=_mm256_unpacklo_pd(a,b), hi=_mm256_unpackhi_pd(a,b);
    const auto lo2=_mm256_unpacklo_pd(c,d), hi2=_mm256_unpackhi_pd(c,d);
    return {_mm256_permute2f128_pd(lo,lo2,0x20),_mm256_permute2f128_pd(hi,hi2,0x20),
            _mm256_permute2f128_pd(lo,lo2,0x31),_mm256_permute2f128_pd(hi,hi2,0x31)};
}

Columns gather(const Primitive* input) {
    return transpose(_mm256_loadu_pd(&input[0].rho),_mm256_loadu_pd(&input[1].rho),
                     _mm256_loadu_pd(&input[2].rho),_mm256_loadu_pd(&input[3].rho));
}

Columns gather(const Gas* input) {
    return transpose(_mm256_loadu_pd(&input[0].mass),_mm256_loadu_pd(&input[1].mass),
                     _mm256_loadu_pd(&input[2].mass),_mm256_loadu_pd(&input[3].mass));
}

template<class State>
void scatter(Columns c, State* output, double State::*first) {
    const auto rows=transpose(c.rho.value,c.u.value,c.p.value,c.fresh.value);
    _mm256_storeu_pd(&(output[0].*first),rows.rho.value);
    _mm256_storeu_pd(&(output[1].*first),rows.u.value);
    _mm256_storeu_pd(&(output[2].*first),rows.p.value);
    _mm256_storeu_pd(&(output[3].*first),rows.fresh.value);
}

template<bool variable> Columns offset(Columns c,Columns s,Vec4 fraction) {
    const auto density=c.rho+s.rho*fraction;
    auto fresh=c.fresh+s.fresh*fraction;
    if constexpr(variable) {
        const auto ratio=(c.fresh*c.rho+s.fresh*fraction)/density;
        fresh=_mm256_min_pd(Vec4(1).value,_mm256_max_pd(_mm256_setzero_pd(),ratio.value));
    }
    return {density,c.u+s.u*fraction,c.p+s.p*fraction,fresh};
}

Vec4 choose(Vec4 no,Vec4 yes,__m256d mask) { return _mm256_blendv_pd(no.value,yes.value,mask); }

Columns choose(Columns no,Columns yes,__m256d mask) {
    return {choose(no.rho,yes.rho,mask),choose(no.u,yes.u,mask),choose(no.p,yes.p,mask),choose(no.fresh,yes.fresh,mask)};
}

Vec4 nonnegative(Vec4 x) { return _mm256_max_pd(_mm256_setzero_pd(),x.value); }
Vec4 root(Vec4 x) { return _mm256_sqrt_pd(x.value); }

struct CaloricColumns {
    Vec4 r,baseCv,rise;

    Vec4 cv(Vec4 t) const {
        const auto x=nonnegative(t-Vec4(CaloricGas::onset));
        const auto ratio=Vec4(CaloricGas::scale)/(Vec4(CaloricGas::scale)+x);
        return baseCv+rise*(Vec4(1)-ratio*ratio);
    }

    Vec4 energy(Vec4 t) const {
        const auto x=nonnegative(t-Vec4(CaloricGas::onset));
        return baseCv*t+rise*x*(x/(Vec4(CaloricGas::scale)+x));
    }

    Vec4 temperature(Vec4 energy) const {
        const auto shifted=energy-baseCv*Vec4(CaloricGas::onset);
        const auto warm=_mm256_cmp_pd(shifted.value,_mm256_setzero_pd(),_CMP_GT_OQ);
        const auto positive=nonnegative(shifted);
        const auto b=baseCv*Vec4(CaloricGas::scale)-positive;
        const auto c=positive*Vec4(CaloricGas::scale);
        const auto upperCv=baseCv+rise;
        const auto discriminant=root(b*b+Vec4(4)*upperCv*c);
        const auto nonnegativeB=_mm256_cmp_pd(b.value,_mm256_setzero_pd(),_CMP_GE_OQ);
        // Use the stable form of the positive root in each lane. Select the
        // divisor first so an unused branch cannot divide by zero.
        const auto numerator=choose(discriminant-b,Vec4(2)*c,nonnegativeB);
        const auto denominator=choose(Vec4(2)*upperCv,discriminant+b,nonnegativeB);
        return choose(energy/baseCv,Vec4(CaloricGas::onset)+numerator/denominator,warm);
    }
};

CaloricColumns caloricColumns(Vec4 fraction) {
    const Vec4 fresh=_mm256_min_pd(nonnegative(fraction).value,Vec4(1).value);
    return {Vec4(productCaloric.r)+Vec4(airCaloric.r-productCaloric.r)*fresh,
            Vec4(productCaloric.baseCv)+Vec4(airCaloric.baseCv-productCaloric.baseCv)*fresh,
            Vec4(productCaloric.rise)+Vec4(airCaloric.rise-productCaloric.rise)*fresh};
}

template<bool variable> Vec4 gasTemperature(Columns w) {
    if constexpr(variable) return w.p/(w.rho*caloricColumns(w.fresh).r);
    else return w.p/(w.rho*Vec4(gasR));
}

struct WaveProperties { Vec4 speed,internal; };

template<bool variable> WaveProperties waveProperties(Columns w) {
    if constexpr(variable) {
        const auto gas=caloricColumns(w.fresh);
        const auto rt=w.p/w.rho;
        const auto t=rt/gas.r;
        return {root((Vec4(1)+gas.r/gas.cv(t))*rt),w.rho*gas.energy(t)};
    } else {
        return {root(Vec4(gammaGas)*w.p/w.rho),w.p*Vec4(1/(gammaGas-1))};
    }
}

template<bool variable> Vec4 conservativePressure(Columns q,Vec4 kinetic) {
    const auto internal=q.p-kinetic;
    if constexpr(variable) {
        const auto gas=caloricColumns(q.fresh/q.rho);
        return q.rho*gas.r*gas.temperature(internal/q.rho);
    } else {
        return internal*Vec4(gammaGas-1);
    }
}

template<bool variable> Vec4 cflRate(Columns q,Vec4 kinetic,Vec4 speed,Vec4 drag,Vec4 transfer,double dx) {
    Vec4 c=0.0,cv=cvGas;
    if constexpr(variable) {
        const auto gas=caloricColumns(q.fresh/q.rho);
        const auto t=gas.temperature((q.p-kinetic)/q.rho);
        cv=gas.cv(t);
        c=root((Vec4(1)+gas.r/cv)*gas.r*t);
    } else {
        const auto p=conservativePressure<false>(q,kinetic);
        c=root(Vec4(gammaGas)*p/q.rho);
    }
    const auto wave=(speed+c)*Vec4(1/dx);
    const auto relax=drag*speed+transfer/(q.rho*cv);
    return _mm256_max_pd(wave.value,relax.value);
}

template<bool variable> int solve(Columns l,Columns r,Gas* output) {
    const auto left=waveProperties<variable>(l),right=waveProperties<variable>(r);
    const auto al=left.speed,ar=right.speed;
    const auto sl0=l.u-al, sl1=r.u-ar, sr0=l.u+al, sr1=r.u+ar;
    const Vec4 sl=_mm256_min_pd(sl0.value,sl1.value), sr=_mm256_max_pd(sr0.value,sr1.value);
    const auto lm=l.rho*l.u, rm=r.rho*r.u;
    const auto le=left.internal+Vec4(0.5)*lm*l.u;
    const auto re=right.internal+Vec4(0.5)*rm*r.u;
    const Columns lf{lm,lm*l.u+l.p,(le+l.p)*l.u,lm*l.fresh};
    const Columns rf{rm,rm*r.u+r.p,(re+r.p)*r.u,rm*r.fresh};
    const auto ml=l.rho*(sl-l.u), mr=r.rho*(sr-r.u);
    const auto starVelocity=(r.p-l.p+ml*l.u-mr*r.u)/(ml-mr);
    const auto zero=_mm256_setzero_pd();
    const auto onLeft=_mm256_cmp_pd(starVelocity.value,zero,_CMP_GE_OQ);
    const auto w=choose(r,l,onLeft), f=choose(rf,lf,onLeft);
    const auto speed=choose(sr,sl,onLeft), energy=choose(re,le,onLeft);
    const auto difference=speed-w.u;
    const auto density=w.rho*difference/(speed-starVelocity);
    const auto starEnergy=density*(energy/w.rho+(starVelocity-w.u)*(starVelocity+w.p/(w.rho*difference)));
    const auto starMomentum=density*starVelocity;
    const Columns star{
        f.rho+(density-w.rho)*speed,
        f.u+(starMomentum-w.rho*w.u)*speed,
        f.p+(starEnergy-energy)*speed,
        f.fresh+(density-w.rho)*w.fresh*speed
    };
    const auto supersonicLeft=_mm256_cmp_pd(sl.value,zero,_CMP_GE_OQ);
    const auto supersonicRight=_mm256_cmp_pd(sr.value,zero,_CMP_LE_OQ);
    scatter(choose(choose(star,rf,supersonicRight),lf,supersonicLeft),output,&Gas::mass);
    const auto withinLeft=_mm256_cmp_pd(starVelocity.value,sl.value,_CMP_GT_OQ);
    const auto withinRight=_mm256_cmp_pd(starVelocity.value,sr.value,_CMP_LT_OQ);
    const auto positiveDensity=_mm256_cmp_pd(density.value,zero,_CMP_GT_OQ);
    const auto kinetic=(Vec4(0.5)*starMomentum*starVelocity).value;
    const auto positiveEnergy=_mm256_cmp_pd(starEnergy.value,kinetic,_CMP_GT_OQ);
    const auto finiteEnergy=_mm256_cmp_pd(starEnergy.value,_mm256_set1_pd(HUGE_VAL),_CMP_LT_OQ);
    const auto admissible=_mm256_and_pd(_mm256_and_pd(withinLeft,withinRight),
        _mm256_and_pd(_mm256_and_pd(positiveDensity,positiveEnergy),finiteEnergy));
    return _mm256_movemask_pd(_mm256_or_pd(admissible,_mm256_or_pd(supersonicLeft,supersonicRight)));
}

Vec4 field(const std::array<double, 4>& values) {
    return _mm256_loadu_pd(values.data());
}

bool validColumns(Columns q, Vec4 kinetic) {
    const auto zero=_mm256_setzero_pd();
    const auto inf=_mm256_set1_pd(HUGE_VAL);
    const auto sign=_mm256_set1_pd(-0.0);
    const auto finite=_mm256_and_pd(_mm256_cmp_pd(q.rho.value,inf,_CMP_LT_OQ),
                   _mm256_and_pd(_mm256_cmp_pd(_mm256_andnot_pd(sign,q.u.value),inf,_CMP_LT_OQ),
                                 _mm256_cmp_pd(q.p.value,inf,_CMP_LT_OQ)));
    const auto mass=_mm256_cmp_pd(q.rho.value,zero,_CMP_GT_OQ);
    const auto energy=_mm256_cmp_pd(q.p.value,kinetic.value,_CMP_GT_OQ);
    const auto lt=_mm256_cmp_pd(q.fresh.value,(Vec4(1+1e-10)*q.rho).value,_CMP_LE_OQ);
    const auto gt=_mm256_cmp_pd(q.fresh.value,(Vec4(-1e-10)*q.rho).value,_CMP_GE_OQ);
    return _mm256_movemask_pd(_mm256_and_pd(_mm256_and_pd(finite,mass),
            _mm256_and_pd(energy,_mm256_and_pd(lt,gt))))==15;
}

} // namespace

template<bool variable> int pipePrimitive(const Gas* state, Primitive* output, int cells) {
    const int vectorCount = cells & ~3;
    for (int i = 0; i < vectorCount; i += 4) {
        const auto q = gather(state + i);
        const auto u = q.u / q.rho;
        const auto p = conservativePressure<variable>(q,Vec4(0.5)*q.u*u);
        scatter(Columns{q.rho, u, p, q.fresh / q.rho}, output + i, &Primitive::rho);
    }
    return vectorCount;
}

int pipePrimitiveAvx2(const Gas* state, Primitive* output, int cells, bool variable) {
    return variable?pipePrimitive<true>(state,output,cells):pipePrimitive<false>(state,output,cells);
}

template<bool variable> Vec4 slopeSample(const Primitive& w) {
    const auto state=_mm256_loadu_pd(&w.rho);
    if constexpr(variable) {
        const double fresh=w.rho*w.freshFraction;
        return _mm256_blend_pd(state,_mm256_setr_pd(w.rho-fresh,0,0,fresh),9);
    } else {
        return state;
    }
}

template<bool variable> void pipeSlopes(const Primitive* state, Primitive* slopes, int cells) {
    // Each vector holds the four primitive variables of one cell.
    const Vec4 zero = 0.0;
    Vec4 before = slopeSample<variable>(state[0]);
    Vec4 center = slopeSample<variable>(state[1]);
    for (int i = 1; i < cells - 1; ++i) {
        const Vec4 after = slopeSample<variable>(state[i + 1]);
        const auto a = Vec4(1.5) * (center - before);
        const auto b = Vec4(1.5) * (after - center);
        const auto c = Vec4(0.5) * (after - before);
        const auto limitedPositive = _mm256_max_pd(zero.value,
            _mm256_min_pd(_mm256_min_pd(a.value, b.value), c.value));
        const auto limitedNegative = _mm256_min_pd(zero.value,
            _mm256_max_pd(_mm256_max_pd(a.value, b.value), c.value));
        auto limited=_mm256_add_pd(limitedPositive,limitedNegative);
        if constexpr(variable) {
            const auto fresh=_mm256_permute4x64_pd(limited,_MM_SHUFFLE(3,3,3,3));
            limited=_mm256_blend_pd(limited,_mm256_add_pd(limited,fresh),1);
        }
        _mm256_storeu_pd(&slopes[i].rho,limited);
        before = center;
        center = after;
    }
}

void pipeSlopesAvx2(const Primitive* state, Primitive* slopes, int cells, bool variable) {
    if(variable) pipeSlopes<true>(state,slopes,cells);
    else pipeSlopes<false>(state,slopes,cells);
}

template<bool variable> int pipeFlux(const Primitive* state,const Primitive* slopes,Gas* flux,int count) {
    const int vectorCount=count&~3;
    for(int i=0;i<vectorCount;i+=4) {
        auto l=gather(state+i),r=gather(state+i+1);
        if(slopes) {
            l=offset<variable>(l,gather(slopes+i),0.5);
            r=offset<variable>(r,gather(slopes+i+1),-0.5);
        }
        const int valid=solve<variable>(l,r,flux+i);
        if(valid!=15) {
            for(int lane=0;lane<4;++lane) {
                if(valid&(1<<lane)) continue;
                const int face=i+lane;
                const auto a=slopes?reconstruct(state[face],slopes[face],0.5,variable):state[face];
                const auto b=slopes?reconstruct(state[face+1],slopes[face+1],-0.5,variable):state[face+1];
                flux[face]=hllc(a,b,variable);
            }
        }
    }
    return vectorCount;
}

int pipeFluxAvx2(const Primitive* state,const Primitive* slopes,Gas* flux,int count,bool variable) {
    return variable?pipeFlux<true>(state,slopes,flux,count):pipeFlux<false>(state,slopes,flux,count);
}

template<bool variable>
int pipeRk(Primitive* state,const PipeCellColumns* cells,const Gas* flux,const Gas* source,
               const Gas* initial,Gas* output,int count,double dt,bool& valid,double& heat,
               double dx,double* nextRate) {
    const int vectorCount=count&~3;
    Vec4 heatTotal=0.0;
    auto largest=_mm256_setzero_pd();
    const auto sign=_mm256_set1_pd(-0.0);
    for(int i=0;i<vectorCount;i+=4) {
        const auto w=gather(state+i);
        const auto& geometry=cells[i/4];
        const auto al=field(geometry.areaLeft), ar=field(geometry.areaRight);
        const auto iv=field(geometry.inverseVolume);
        const auto drag=field(geometry.drag);
        const auto transfer=field(geometry.heat);
        const auto target=field(geometry.wallTemperature);
        const auto fl=gather(flux+i),fr=gather(flux+i+1),q=gather(source+i);
        const auto force=Vec4(-1)*drag*w.rho*w.u*Vec4(_mm256_andnot_pd(_mm256_set1_pd(-0.0),w.u.value));
        const auto wall=transfer*(target-gasTemperature<variable>(w));
        heatTotal=heatTotal+wall/iv;
        const Vec4 step=dt;
        Columns result{
            q.rho+(fl.rho*al-fr.rho*ar)*iv*step,
            q.u+((fl.u*al-fr.u*ar)*iv+force+w.p*(ar-al)*iv)*step,
            q.p+((fl.p*al-fr.p*ar)*iv+wall)*step,
            q.fresh+(fl.fresh*al-fr.fresh*ar)*iv*step};
        if(initial) {
            const auto prior=gather(initial+i);
            const Vec4 half=0.5;
            result={(prior.rho+result.rho)*half,(prior.u+result.u)*half,
                    (prior.p+result.p)*half,(prior.fresh+result.fresh)*half};
        }
        const auto speed = result.u / result.rho;
        const auto kinetic = Vec4(0.5) * result.u * speed;
        const bool admissible = validColumns(result, kinetic);
        valid &= admissible;
        if (nextRate && admissible) {
            const Vec4 absolute = _mm256_andnot_pd(sign, speed.value);
            const auto rate=cflRate<variable>(result,kinetic,absolute,drag,transfer,dx);
            largest = _mm256_max_pd(largest,rate.value);
        }
        if (admissible) {
            const auto pressure = conservativePressure<variable>(result, kinetic);
            scatter(Columns{result.rho, speed, pressure, result.fresh / result.rho}, state+i, &Primitive::rho);
        }
        scatter(result,output+i,&Gas::mass);
    }
    double values[4]{};
    _mm256_storeu_pd(values,heatTotal.value);
    heat+=values[0]+values[1]+values[2]+values[3];
    if (nextRate) {
        _mm256_storeu_pd(values, largest);
        for (const double value : values) *nextRate = upper(*nextRate, value);
    }
    return vectorCount;
}

int pipeRkAvx2(Primitive* state,const PipeCellColumns* cells,const Gas* flux,const Gas* source,
               const Gas* initial,Gas* output,int count,double dt,bool& valid,double& heat,
               double dx,double* nextRate,bool variable) {
    return variable?pipeRk<true>(state,cells,flux,source,initial,output,count,dt,valid,heat,dx,nextRate)
                   :pipeRk<false>(state,cells,flux,source,initial,output,count,dt,valid,heat,dx,nextRate);
}

template<bool variable>
int pipeCfl(const Gas* state,const PipeCellColumns* cells,int count,double dx,double& rate) {
    const int vectorCount=count&~3;
    const auto sign=_mm256_set1_pd(-0.0);
    auto largest=_mm256_setzero_pd();
    for(int i=0;i<vectorCount;i+=4) {
        const auto q=gather(state+i);
        const auto u=q.u/q.rho;
        const Vec4 speed=_mm256_andnot_pd(sign,u.value);
        const auto& geometry=cells[i/4];
        const auto bound=cflRate<variable>(q,Vec4(0.5)*q.u*u,speed,
                field(geometry.drag),field(geometry.heat),dx);
        largest=_mm256_max_pd(largest,bound.value);
    }
    double values[4]{};
    _mm256_storeu_pd(values,largest);
    for(const double value:values) rate=upper(rate,value);
    return vectorCount;
}

int pipeCflAvx2(const Gas* state,const PipeCellColumns* cells,int count,double dx,double& rate,bool variable) {
    return variable?pipeCfl<true>(state,cells,count,dx,rate):pipeCfl<false>(state,cells,count,dx,rate);
}

} // namespace kinetra
