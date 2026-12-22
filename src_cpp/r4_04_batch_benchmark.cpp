#include <Eigen/Dense>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using Cloud = Eigen::Matrix<double,3,Eigen::Dynamic,Eigen::ColMajor>;
using Clock = std::chrono::steady_clock;
int main()
{
    constexpr Eigen::Index N=640*480;
    constexpr int warmup=10, samples=60;
    Eigen::setNbThreads(1);
    Cloud p(3,N), out(3,N);
    for(Eigen::Index i=0;i<N;++i)
        p.col(i) << (i%640)*0.001, (i/640)*0.001, 1.0+(i%17)*0.01;
    Eigen::Matrix3d R;
    R << -2./3, 2./15, 11./15,
          2./3,-1./3,  2./3,
          1./3,14./15, 2./15;
    const Eigen::Vector3d t(0.3,-0.1,0.8);
    auto compute=[&](){
        out.noalias()=R*p;
        out.colwise()+=t;
        // GCC compiler barrier: force the output to be materialized.
        asm volatile("" : : "g"(out.data()) : "memory");
    };
    auto verify=[&](){
        if(!out.allFinite()) throw std::runtime_error("NONFINITE_OUTPUT");
        double max_error=0;
        for(Eigen::Index i=0;i<N;++i){
            const double x=p(0,i),y=p(1,i),z=p(2,i);
            Eigen::Vector3d ref(( -10*x+2*y+11*z)/15+0.3,
                                ( 10*x-5*y+10*z)/15-0.1,
                                ( 5*x+14*y+2*z)/15+0.8);
            max_error=std::max(max_error,(out.col(i)-ref).cwiseAbs().maxCoeff());
        }
        if(max_error>1e-9) throw std::runtime_error("REFERENCE_MISMATCH");
        return max_error;
    };
    compute(); verify();
    for(int i=0;i<warmup;++i) compute();
    std::cout << std::setprecision(17);
    for(int i=0;i<samples;++i){
        auto a=Clock::now();
        compute();
        auto b=Clock::now();
        std::cout << "SAMPLE_NS " << std::chrono::duration_cast<std::chrono::nanoseconds>(b-a).count() << '\n';
    }
    std::cout << "MAX_COMPONENT_ERROR " << verify() << '\n';
    std::cout << "CHECKSUM " << out.sum() << '\n';
}
