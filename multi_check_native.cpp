// Optional acceleration for the independent Python checker. No planner code is used.
// Build: g++ -O3 -std=c++11 -shared -fPIC multi_check_native.cpp -o build/multi_check_native.so
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace {
struct P { double x, y; };
P sub(P a, P b) { return {a.x-b.x, a.y-b.y}; }
double cross(P a, P b) { return a.x*b.y-a.y*b.x; }
double point_segment(P p, P a, P b) {
    P d=sub(b,a), q=sub(p,a);
    double t=std::max(0., std::min(1., (q.x*d.x+q.y*d.y)/std::max(1e-18,d.x*d.x+d.y*d.y)));
    return std::hypot(q.x-t*d.x,q.y-t*d.y);
}
double segment_distance(P a, P b, P c, P d) {
    P u=sub(b,a), v=sub(d,c), w=sub(c,a);
    double den=cross(u,v);
    if (den != 0.) {
        double t=cross(w,v)/den, s=cross(w,u)/den;
        if (t>=0. && t<=1. && s>=0. && s<=1.) return 0.;
    }
    return std::min(std::min(point_segment(a,c,d),point_segment(b,c,d)),
                    std::min(point_segment(c,a,b),point_segment(d,a,b)));
}
double box_gap(double a, double b, double c, double d) {
    return std::max(0.,std::max(std::min(a,b)-std::max(c,d),std::min(c,d)-std::max(a,b)));
}
}

extern "C" double paths_distance(const double* p, int n, const double* q, int m) {
    double best=INFINITY;
    for(int i=0;i<n-1;++i) {
        P a{p[2*i],p[2*i+1]},b{p[2*i+2],p[2*i+3]};
        for(int j=0;j<m-1;++j) {
            P c{q[2*j],q[2*j+1]},d{q[2*j+2],q[2*j+3]};
            double gx=box_gap(a.x,b.x,c.x,d.x),gy=box_gap(a.y,b.y,c.y,d.y);
            if(gx*gx+gy*gy>=best*best) continue;
            best=std::min(best,segment_distance(a,b,c,d));
            if(best==0.) return 0.;
        }
    }
    return best;
}

extern "C" double path_clearance(const double* p, int n, const uint8_t* grid,
                                 int size, double origin, double res, double reach) {
    double best=reach;
    for(int i=0;i<n-1;++i) {
        P a{p[2*i],p[2*i+1]},b{p[2*i+2],p[2*i+3]};
        int lx=std::max(0,std::min(size-1,int(std::floor((std::min(a.x,b.x)-reach-origin)/res))));
        int hx=std::max(0,std::min(size-1,int(std::floor((std::max(a.x,b.x)+reach-origin)/res))));
        int ly=std::max(0,std::min(size-1,int(std::floor((std::min(a.y,b.y)-reach-origin)/res))));
        int hy=std::max(0,std::min(size-1,int(std::floor((std::max(a.y,b.y)+reach-origin)/res))));
        for(int x=lx;x<=hx;++x) for(int y=ly;y<=hy;++y) {
            if(!grid[x*size+y]) continue;
            double x0=origin+x*res,y0=origin+y*res,x1=x0+res,y1=y0+res;
            double gx=box_gap(a.x,b.x,x0,x1),gy=box_gap(a.y,b.y,y0,y1);
            if(gx*gx+gy*gy>=best*best) continue;
            // Endpoints inside a square, or a crossing with any of its four edges.
            if((a.x>=x0&&a.x<=x1&&a.y>=y0&&a.y<=y1) ||
               (b.x>=x0&&b.x<=x1&&b.y>=y0&&b.y<=y1)) return 0.;
            P c{x0,y0},d{x1,y0},e{x1,y1},f{x0,y1};
            best=std::min(best,std::min(std::min(segment_distance(a,b,c,d),segment_distance(a,b,d,e)),
                                      std::min(segment_distance(a,b,e,f),segment_distance(a,b,f,c))));
            if(best==0.) return 0.;
        }
    }
    return best;
}
