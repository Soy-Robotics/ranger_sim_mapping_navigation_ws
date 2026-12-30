// Stream deskewed RGB samples and build a repeated-observation voxel map.
// Indexed on the integer grid to keep memory independent of duplicate returns.
#include <cmath>
#include <algorithm>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <unordered_map>
#include <vector>

struct Raw {float xyz[3], dt; uint32_t rgb;};
struct Point {float xyz[3]; uint8_t r,g,b,pad;};
static_assert(sizeof(Raw)==20 && sizeof(Point)==16);
struct Seen {uint32_t first; bool repeated;};
constexpr int bits=21, zero=1<<(bits-1);
constexpr uint64_t mask=(uint64_t(1)<<bits)-1;
int main(int argc, char **argv) try {
    if (argc!=7) throw std::runtime_error("accumulate raw transforms xyz rgb voxel hz");
    std::ifstream raw(argv[1],std::ios::binary), transforms(argv[2]);
    std::ofstream geom(argv[3],std::ios::binary), samples(argv[4],std::ios::binary);
    if(!transforms || !raw || !geom || !samples) throw std::runtime_error("cannot open reconstruction files");
    double voxel=std::stod(argv[5]), hz=std::stod(argv[6]);
    if(!(voxel>0 && hz>0)) throw std::runtime_error("invalid resolution");
    std::unordered_map<uint64_t, Seen> cells;
    cells.reserve(1000000);
    std::vector<Raw> input;
    std::vector<Point> color;
    uint32_t index=0;
    size_t count,total=0,colors=0;
    // Rows contain the return count and sensor-to-world matrices at the start,
    // midpoint and end of a scan. Piecewise interpolation preserves beam time.
    while(transforms>>count) {
        if(count>20000000) throw std::runtime_error("invalid frame size");
        double A[3][12];
        for(auto &mat:A) for(auto &v:mat)
            if(!(transforms>>v) || !std::isfinite(v)) throw std::runtime_error("invalid matrix");
        input.resize(count);
        if(!raw.read(reinterpret_cast<char*>(input.data()), count*sizeof(Raw)))
            throw std::runtime_error("incomplete raw scan");
        color.clear();
        for(const auto &p:input) {
            const double t=std::clamp(double(p.dt)*hz*2.,0.,2.);
            const int segment=(t>=1);
            const double f=t-segment;
            uint64_t key=0;
            Point v{};
            for(int j=0;j<3;j++) {
                const double *a=A[segment]+j*4,*b=A[segment+1]+j*4;
                const auto project=[&p](const double *c){
                    return c[0]*p.xyz[0]+c[1]*p.xyz[1]+c[2]*p.xyz[2]+c[3];
                };
                double coord=(1-f)*project(a)+f*project(b);
                if(!std::isfinite(coord) || std::abs(coord/voxel)>zero-2)
                    throw std::runtime_error("voxel index out of bounds");
                v.xyz[j]=float(coord);
                key=(key<<bits)+uint64_t(std::floor(coord/voxel)+zero);
            }
            if(v.xyz[2]<-.15f || v.xyz[2]>15.f) continue;
            auto entry=cells.try_emplace(key,Seen{index,false});
            auto &seen=entry.first->second;
            if(!seen.repeated && seen.first!=index) {
                seen.repeated=true;
                float center[3];
                for (int i=2;i>=0;i--,key>>=bits)
                    center[i]=float((int(key & mask)-zero+.5)*voxel);
                geom.write(reinterpret_cast<const char*>(center),sizeof(center));
                ++total;
            }
            if (p.rgb&0xffffff) {
                v.r=p.rgb>>16;v.g=p.rgb>>8;v.b=p.rgb;
                color.push_back(v);
            }
        }
        if(cells.size()>40000000)
            throw std::runtime_error("very large scene, increase --voxel or reduce --far");
        samples.write(reinterpret_cast<const char*>(color.data()),color.size()*sizeof(Point));
        if(!samples || !geom) throw std::runtime_error("write failed; check free disk space");
        colors+=color.size();
        ++index;
        if(index%250==0) std::cout<<"Fused "<<index<<" scans, "<<total<<" persistent voxels"<<std::endl;
    }
    if (!transforms.eof() || raw.peek()!=EOF || !total || !colors)
        throw std::runtime_error("inconsistent or empty reconstruction");
    geom.close();samples.close();
    if(!samples || !geom) throw std::runtime_error("could not finish writing reconstruction");
    std::cout<<"Total: "<<total<<" voxels, "<<colors<<" RGB samples"<<std::endl;
    return 0;
} catch (const std::exception &err) {
    std::cerr<<err.what()<<std::endl;
    return 1;
}
