#include <pidstack/pidstack.hpp>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <random>
using namespace pidstack;
void check(bool ok) { if (!ok) { std::cerr << "component check failed\n"; std::exit(1); } }
template<class T> void near(T actual,long double expected) {
    check(std::abs(static_cast<long double>(actual)-expected)<=128*std::numeric_limits<T>::epsilon()*std::max(1.L,std::abs(expected)));
}
template<class T> void test() {
    using R=Range<T>;
    const T inf=std::numeric_limits<T>::infinity(), nan=std::numeric_limits<T>::quiet_NaN();
    R a{-1,1};
    check(a.validate() && R{}.validate() && R{1,1}.validate());
    check(!R{2,1}.validate() && !R{nan,1}.validate() && !R{inf,inf}.validate() && !R{-inf,-inf}.validate());
    near(a.clamp(2),1); near(a.clamp(-2),-1); near(a.clamp(0),0);
    for (auto b : {R{-3,-2},R{2,3},R{0,2},R{1,2}}) {
        auto c=a.constrain(b); check(c.validate() && c.lower>=a.lower && c.upper<=a.upper);
        near(c.lower,a.clamp(b.lower)); near(c.upper,a.clamp(b.upper));
    }
    LowPassFilter<T> l({1});
    near(l.update(1,3),.75L); near(l.update(1,3),.9375L);
    check(!l.configure({nan})); near(l.config().tau,1); near(l.update(1,3),.984375L);
    check(l.configure({0})); near(l.update(2,1),2); check(l.configure({1}));
    near(l.update(0,1),1); l.reset(4); near(l.update(0,std::chrono::seconds(1)),2);
    const T max=std::numeric_limits<T>::max();
    l.reset(-max); check(l.configure({max})); near(l.update(max,max),0);
    Differentiator<T> d({1});
    near(d.update(2,1),1); near(d.update(2,1),.5L);
    check(!d.configure({-1})); near(d.config().tau,1); near(d.update(2,1),.25L);
    check(d.configure({0})); near(d.update(4,2),1); check(d.configure({1}));
    near(d.update(4,1),.5L); d.reset(4,2); near(d.update(4,std::chrono::seconds(1)),1);
    d.reset(); near(d.update(1,std::numeric_limits<T>::min()),1);
    RateLimiter<T> r({2,1});
    near(r.update(10,1),2); near(r.reachable(2).upper,6); near(r.reachable(2).lower,0);
    near(r.update(-10,1),1); near(r.update(0,2),0);
    check(!r.configure({inf,1})); near(r.config().rise_rate,2);
    check(r.configure({0,0})); near(r.update(10,1),0);
    r.reset(-2); check(r.configure(RateLimiterConfig<T>::symmetric(3)));
    near(r.update(10,std::chrono::seconds(1)),1); near(r.update(2,1),2);
    std::mt19937 rng(43);
    std::uniform_real_distribution<double> input(-10,10), time(.05,2);
    l.reset(); d.reset(); r.reset(); check(l.configure({T(.7)})); check(d.configure({T(.7)})); check(r.configure({2,1}));
    long double y=0,q=0,prev=0,u=0;
    for(int i=0;i<10000;++i) {
        T x=static_cast<T>(input(rng)), dt=static_cast<T>(time(rng));
        long double t=dt,tau=l.config().tau;
        y=(tau*y+t*x)/(tau+t);
        q=(tau*q+static_cast<long double>(x)-prev)/(tau+t); prev=x;
        u=std::min(u+2*t,std::max(u-t,static_cast<long double>(x)));
        near(l.update(x,dt),y); near(d.update(x,dt),q); near(r.update(x,dt),u);
    }
}
int main(){test<float>();test<double>();}
