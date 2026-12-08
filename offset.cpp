#include "offset.h"
#include <array>
#include <vector>

namespace voxel_offset {
namespace {
struct source_chunk {
    voxel_chunk* chunk=nullptr;
    const unsigned char* bytes=nullptr;
    bool full=false;
    unsigned char byte(size_t x,size_t y,size_t z,size_t cs) const {
        if(!chunk) return 0;
        if(full) return 255;
        if(bytes) return bytes[x+cs*(y+cs*z)];
        // Preserve compressed planar chunks without materializing the grid.
        unsigned char result=0;
        for(size_t bit=0;bit<8;++bit)
            if(chunk->Get(make_vec(x,y,z*8+bit))) result |= 1u<<bit;
        return result;
    }
};
}

void packed(const chunked_voxel_storage& input,chunked_voxel_storage& output,
            const std::function<void(float)>& notify) {
    const size_t cs=input.chunk_size(), nb=cs/8, plane=cs*cs, padded=cs+2;
    const auto counts=input.num_chunks();
    auto bounds=input.bounds();
    if(input.count()==0) { if(notify) notify(1); return; }
    const auto first=(bounds[0]-bounds[0].minimum(make_vec<size_t>(1,1,1)))/cs;
    const auto last=((bounds[1]+size_t(1))/cs).minimum(counts-size_t(1));
    const auto extent=last-first+size_t(1);
    const size_t total=extent.get(0)*extent.get(1)*extent.get(2);
    voxel_progress::reporter progress("chunks",total);
    size_t completed=0;
    // Two byte-wide halos in Z supply carries for the packed one-bit shift.
    std::vector<unsigned char> halo(padded*padded*(nb+2));
    std::vector<unsigned char> horizontal(cs*padded*(nb+2));
    std::vector<unsigned char> xy(plane*(nb+2)), mask(plane*nb);
    for(size_t cz=first.get(2);cz<=last.get(2);++cz)
    for(size_t cy=first.get(1);cy<=last.get(1);++cy)
    for(size_t cx=first.get(0);cx<=last.get(0);++cx) {
        const auto target=make_vec(cx,cy,cz);
        std::array<source_chunk,27> sources{};
        bool any=false;
        for(int dz=-1;dz<=1;++dz) for(int dy=-1;dy<=1;++dy) for(int dx=-1;dx<=1;++dx) {
            const auto c=target.as<int64_t>()+make_vec<int64_t>(dx,dy,dz);
            if((c<0).any() || (c>=counts.as<int64_t>()).any()) continue;
            auto* chunk=input.get_chunk(c.as<size_t>());
            if(!chunk || !chunk->count()) continue;
            auto& source=sources[(dx+1)+3*((dy+1)+3*(dz+1))];
            source.chunk=chunk;
            source.full=chunk->count()==cs*cs*cs;
            if(chunk->is_explicit()) source.bytes=static_cast<continuous_voxel_storage<bit_t>*>(chunk)->data();
            any=true;
        }
        // A full input chunk cannot contribute any output after subtraction.
        if(any && !sources[13].full) {
            for(size_t z=0;z<nb+2;++z) {
                const size_t iz=z==0 ? 0 : z==nb+1 ? 2 : 1;
                const size_t lz=z==0 ? nb-1 : z==nb+1 ? 0 : z-1;
                for(size_t y=0;y<padded;++y) {
                    const size_t iy=y==0 ? 0 : y==cs+1 ? 2 : 1;
                    const size_t ly=y==0 ? cs-1 : y==cs+1 ? 0 : y-1;
                    for(size_t x=0;x<padded;++x) {
                        const size_t ix=x==0 ? 0 : x==cs+1 ? 2 : 1;
                        const size_t lx=x==0 ? cs-1 : x==cs+1 ? 0 : x-1;
                        halo[x+padded*(y+padded*z)]=sources[ix+3*(iy+3*iz)].byte(lx,ly,lz,cs);
                    }
                    for(size_t x=0;x<cs;++x) {
                        const size_t h=x+padded*(y+padded*z);
                        horizontal[x+cs*(y+padded*z)]=halo[h]|halo[h+1]|halo[h+2];
                    }
                }
                for(size_t y=0;y<cs;++y) for(size_t x=0;x<cs;++x) {
                    const size_t h=x+cs*(y+padded*z);
                    xy[x+cs*y+plane*z]=horizontal[h]|horizontal[h+cs]|horizontal[h+2*cs];
                }
            }
            bool nonempty=false;
            for(size_t z=0;z<nb;++z) for(size_t y=0;y<cs;++y) for(size_t x=0;x<cs;++x) {
                const size_t i=x+cs*y+plane*z;
                const unsigned v=xy[i+plane];
                const unsigned dilated=v|(v<<1)|(v>>1)|(xy[i]>>7)|(xy[i+2*plane]<<7);
                mask[i]=static_cast<unsigned char>(dilated & ~sources[13].byte(x,y,z,cs));
                nonempty |= mask[i]!=0;
            }
            if(nonempty) {
                output.ensure_continuous_chunk(target);
                output.merge_chunk_occupancy(target,mask.data());
            }
        }
        progress.update(++completed);
        if(notify) notify(float(completed)/total);
    }
    progress.finish();
}
}
