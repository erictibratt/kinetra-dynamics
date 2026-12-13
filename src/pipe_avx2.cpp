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

Columns offset(Columns c,Columns s,Vec4 fraction) {
    return {c.rho+s.rho*fraction,c.u+s.u*fraction,c.p+s.p*fraction,c.fresh+s.fresh*fraction};
}

Vec4 choose(Vec4 no,Vec4 yes,__m256d mask) { return _mm256_blendv_pd(no.value,yes.value,mask); }

Columns choose(Columns no,Columns yes,__m256d mask) {
    return {choose(no.rho,yes.rho,mask),choose(no.u,yes.u,mask),choose(no.p,yes.p,mask),choose(no.fresh,yes.fresh,mask)};
}

Vec4 sound(Columns w) { return _mm256_sqrt_pd((Vec4(gammaGas)*w.p/w.rho).value); }

int solve(Columns l,Columns r,Gas* output) {
    const auto al=sound(l), ar=sound(r);
    const auto sl0=l.u-al, sl1=r.u-ar, sr0=l.u+al, sr1=r.u+ar;
    const Vec4 sl=_mm256_min_pd(sl0.value,sl1.value), sr=_mm256_max_pd(sr0.value,sr1.value);
    const auto lm=l.rho*l.u, rm=r.rho*r.u;
    const auto le=l.p*Vec4(1/(gammaGas-1))+Vec4(0.5)*lm*l.u;
    const auto re=r.p*Vec4(1/(gammaGas-1))+Vec4(0.5)*rm*r.u;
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

Vec4 field(const PipeCell* cells,double PipeCell::*member) {
    return _mm256_setr_pd(cells[0].*member,cells[1].*member,cells[2].*member,cells[3].*member);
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

int pipePrimitiveAvx2(const Gas* state, Primitive* output, int cells) {
    const int vectorCount = cells & ~3;
    for (int i = 0; i < vectorCount; i += 4) {
        const auto q = gather(state + i);
        const auto u = q.u / q.rho;
        const auto p = Vec4(gammaGas - 1) * (q.p - Vec4(0.5) * q.u * u);
        scatter(Columns{q.rho, u, p, q.fresh / q.rho}, output + i, &Primitive::rho);
    }
    return vectorCount;
}

void pipeSlopesAvx2(const Primitive* state, Primitive* slopes, int cells) {
    // Each vector holds the four primitive variables of one cell.
    const Vec4 zero = 0.0;
    Vec4 before = _mm256_loadu_pd(&state[0].rho);
    Vec4 center = _mm256_loadu_pd(&state[1].rho);
    for (int i = 1; i < cells - 1; ++i) {
        const Vec4 after = _mm256_loadu_pd(&state[i + 1].rho);
        const auto a = Vec4(1.5) * (center - before);
        const auto b = Vec4(1.5) * (after - center);
        const auto c = Vec4(0.5) * (after - before);
        const auto limitedPositive = _mm256_max_pd(zero.value,
            _mm256_min_pd(_mm256_min_pd(a.value, b.value), c.value));
        const auto limitedNegative = _mm256_min_pd(zero.value,
            _mm256_max_pd(_mm256_max_pd(a.value, b.value), c.value));
        _mm256_storeu_pd(&slopes[i].rho, _mm256_add_pd(limitedPositive, limitedNegative));
        before = center;
        center = after;
    }
}

int pipeFluxAvx2(const Primitive* state,const Primitive* slopes,Gas* flux,int count) {
    const int vectorCount=count&~3;
    for(int i=0;i<vectorCount;i+=4) {
        auto l=gather(state+i),r=gather(state+i+1);
        if(slopes) {
            l=offset(l,gather(slopes+i),0.5);
            r=offset(r,gather(slopes+i+1),-0.5);
        }
        const int valid=solve(l,r,flux+i);
        if(valid!=15) {
            for(int lane=0;lane<4;++lane) {
                if(valid&(1<<lane)) continue;
                const int face=i+lane;
                const auto a=slopes?reconstruct(state[face],slopes[face],0.5):state[face];
                const auto b=slopes?reconstruct(state[face+1],slopes[face+1],-0.5):state[face+1];
                flux[face]=hllc(a,b);
            }
        }
    }
    return vectorCount;
}

int pipeRkAvx2(const Primitive* state,const PipeCell* cells,const Gas* flux,const Gas* source,
               const Gas* initial,Gas* output,int count,double dt,bool& valid,double& heat,
               double dx,double* nextRate) {
    const int vectorCount=count&~3;
    Vec4 heatTotal=0.0;
    auto largest=_mm256_setzero_pd();
    const auto sign=_mm256_set1_pd(-0.0);
    for(int i=0;i<vectorCount;i+=4) {
        const auto w=gather(state+i);
        const auto al=field(cells+i,&PipeCell::areaLeft), ar=field(cells+i,&PipeCell::areaRight);
        const auto iv=field(cells+i,&PipeCell::inverseVolume);
        const auto drag=field(cells+i,&PipeCell::drag);
        const auto transfer=field(cells+i,&PipeCell::heat);
        const auto target=field(cells+i,&PipeCell::wallTemperature);
        const auto fl=gather(flux+i),fr=gather(flux+i+1),q=gather(source+i);
        const auto force=Vec4(-1)*drag*w.rho*w.u*Vec4(_mm256_andnot_pd(_mm256_set1_pd(-0.0),w.u.value));
        const auto wall=transfer*(target-w.p/(w.rho*Vec4(gasR)));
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
            const auto p = (result.p - kinetic) * Vec4(gammaGas - 1);
            const Vec4 c = _mm256_sqrt_pd((Vec4(gammaGas) * p / result.rho).value);
            const auto wave = (absolute + c) * Vec4(1 / dx);
            const auto relaxation = drag * absolute + transfer / (result.rho * Vec4(cvGas));
            largest = _mm256_max_pd(largest, _mm256_max_pd(wave.value, relaxation.value));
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

int pipeCflAvx2(const Gas* state,const PipeCell* cells,int count,double dx,double& rate) {
    const int vectorCount=count&~3;
    const auto sign=_mm256_set1_pd(-0.0);
    auto largest=_mm256_setzero_pd();
    for(int i=0;i<vectorCount;i+=4) {
        const auto q=gather(state+i);
        const auto u=q.u/q.rho;
        const Vec4 speed=_mm256_andnot_pd(sign,u.value);
        const auto p=(q.p-Vec4(0.5)*q.u*u)*Vec4(gammaGas-1);
        const Vec4 c=_mm256_sqrt_pd((Vec4(gammaGas)*p/q.rho).value);
        const auto wave=(speed+c)*Vec4(1/dx);
        const auto relax=field(cells+i,&PipeCell::drag)*speed+field(cells+i,&PipeCell::heat)/(q.rho*Vec4(cvGas));
        largest=_mm256_max_pd(largest,_mm256_max_pd(wave.value,relax.value));
    }
    double values[4]{};
    _mm256_storeu_pd(values,largest);
    for(const double value:values) rate=upper(rate,value);
    return vectorCount;
}

} // namespace kinetra
