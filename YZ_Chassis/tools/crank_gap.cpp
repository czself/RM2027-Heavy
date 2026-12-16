// Triangle-surface distances for the saved YZ chassis, all quantities mm.
// Reads two cranks, a plate, two beams and two shaft seats in the saved pose.
#include <fcl/fcl.h>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>
using Mesh = fcl::BVHModel<fcl::OBBRSSd>;
using T = fcl::Transform3d;
using V = fcl::Vector3d;
int main() {
    std::ios::sync_with_stdio(false);
    int n;
    double theta0, start, finish, ax, ay;
    if (!(std::cin >> n >> theta0 >> start >> finish >> ax >> ay) || n != 7) return 2;
    std::vector<Mesh> meshes(n);
    std::vector<std::string> names(n);
    double max_r[2]={0.,0.};
    for(int m=0;m<n;++m){
        int nv, nt;
        if(!(std::cin>>names[m]>>nv>>nt) || nv<1 || nv>200000 || nt<1 || nt>200000) return 3;
        std::vector<V> v(nv);
        std::vector<fcl::Triangle> t(nt);
        for(auto& p:v) {
            if(!(std::cin>>p[0]>>p[1]>>p[2]))return 4;
            if(m<2) max_r[m]=std::max(max_r[m],std::hypot(p[0]-ax,p[1]-ay));
        }
        for(auto& face:t) {
            for(int j=0;j<3;j++) if(!(std::cin>>face[j]) || face[j]>=size_t(nv))return 5;
        }
        meshes[m].beginModel(nt,nv);meshes[m].addSubModel(v,t);meshes[m].endModel();
    }
    const double rad=std::acos(-1.)/180.;
    const int steps=int(std::ceil(std::abs(finish-start)/.25));
    const V centre(ax,ay,0.);
    const auto stationary=T::Identity();
    std::cout<<std::setprecision(10);
    for(int i=0;i<2;i++) for(int j=2;j<n;j++) {
        if(j>=5 && j!=5+i) continue;
        double nearest=1e9, at=0;
        for(int k=0;k<=steps;k++){
            const double q=start+(finish-start)*k/steps;
            T motion=T::Identity();
            motion.translate(centre).rotate(Eigen::AngleAxisd((theta0-q)*rad,V::UnitZ())).translate(-centre);
            fcl::DistanceRequestd req; fcl::DistanceResultd res;
            double gap=fcl::distance(&meshes[i],motion,&meshes[j],stationary,req,res);
            if(gap<nearest) {nearest=gap;at=q;}
        }
        // Every angle differs by at most half an interval from a sample.
        // Chord length <= radius times angle. Bound discretization only.
        const double lower=nearest-max_r[i]*std::abs(finish-start)*rad/(2*steps);
        std::cout<<names[i]<<" "<<names[j]<<" "<<steps+1<<" "<<nearest<<" "<<at<<" "<<lower<<"\n";
        if(lower<=0) return 6;
    }
}
