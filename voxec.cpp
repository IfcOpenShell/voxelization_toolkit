// @todo erode for angle slabs

#include "voxec.h"
#include "progress.h"
#include "json_logger.h"

#include <random>
#include <boost/graph/prim_minimum_spanning_tree.hpp>
#include <boost/iterator/counting_iterator.hpp>
#include <boost/iterator/iterator_facade.hpp>
#include <unordered_map>
#include <deque>

namespace voxec_surfaces {
using position = vec_n<3, size_t>;
using packed_normal = normal_and_curvature_t::storage_type;
struct position_equal {
    bool operator()(const position& a, const position& b) const { return (a == b).all(); }
};

Eigen::Vector3d normal_vector(const packed_normal& value) {
    return Eigen::Vector3d(value.nxyz_curv[0], value.nxyz_curv[1], value.nxyz_curv[2]);
}

// An implicit incidence graph keeps memory O(occupied voxels), without storing
// the up to 26 edges per voxel. A virtual root, with heavier edges to every
// vertex, lets a single Boost Prim pass build a minimum spanning forest.
struct normal_graph;
class normal_edges : public boost::iterator_facade<normal_edges,
        std::pair<size_t,size_t>, boost::forward_traversal_tag, std::pair<size_t,size_t>> {
    friend class boost::iterator_core_access;
    const normal_graph* graph_ = nullptr;
    size_t source_ = 0, slot_ = 0, target_ = 0;
    void seek();
    void increment() { ++slot_; seek(); }
    bool equal(const normal_edges& other) const {
        return graph_ == other.graph_ && source_ == other.source_ && slot_ == other.slot_;
    }
    std::pair<size_t,size_t> dereference() const { return {source_,target_}; }
public:
    normal_edges() = default;
    normal_edges(const normal_graph* graph, size_t source, size_t slot)
        : graph_(graph), source_(source), slot_(slot) { seek(); }
};

struct normal_graph {
    using vertex_descriptor = size_t;
    using edge_descriptor = std::pair<size_t,size_t>;
    using directed_category = boost::undirected_tag;
    using edge_parallel_category = boost::disallow_parallel_edge_tag;
    struct traversal_category : boost::incidence_graph_tag, boost::vertex_list_graph_tag {};
    using out_edge_iterator = normal_edges;
    using vertex_iterator = boost::counting_iterator<size_t>;
    using vertices_size_type = size_t;
    using edges_size_type = size_t;
    using degree_size_type = size_t;
    static size_t null_vertex() { return std::numeric_limits<size_t>::max(); }
    struct sample { position point; Eigen::Vector3d normal; };
    std::vector<sample> samples;
    std::unordered_map<position,size_t,std::hash<position>,position_equal> indices;
    int connectedness;
    position extents;
    size_t end_slot(size_t vertex) const { return vertex == samples.size() ? samples.size() : 28; }
};

void normal_edges::seek() {
    const size_t count = graph_->samples.size();
    if (source_ == count) { target_ = slot_; return; }
    const auto& point = graph_->samples[source_].point;
    for (; slot_ < 27; ++slot_) {
        const int dx = int(slot_%3)-1, dy = int(slot_/3%3)-1, dz = int(slot_/9)-1;
        const int axes = (dx!=0)+(dy!=0)+(dz!=0);
        if (!axes || (graph_->connectedness == 6 && axes != 1)) continue;
        position neighbour;
        bool valid = true;
        const int delta[3] = {dx,dy,dz};
        for (size_t a=0; a<3; ++a) {
            if ((delta[a]<0 && point.get(a)==0) ||
                (delta[a]>0 && point.get(a)+1>=graph_->extents.get(a))) { valid=false; break; }
            neighbour.get(a) = point.get(a)+delta[a];
        }
        if (!valid) continue;
        const auto found = graph_->indices.find(neighbour);
        if (found != graph_->indices.end()) { target_=found->second; return; }
    }
    target_ = count;
}

auto vertices(const normal_graph& graph) {
    return std::make_pair(normal_graph::vertex_iterator(0),normal_graph::vertex_iterator(graph.samples.size()+1));
}
size_t num_vertices(const normal_graph& graph) { return graph.samples.size()+1; }
auto out_edges(size_t vertex, const normal_graph& graph) {
    return std::make_pair(normal_edges(&graph,vertex,0),normal_edges(&graph,vertex,graph.end_slot(vertex)));
}
size_t out_degree(size_t vertex, const normal_graph& graph) {
    const auto edges=out_edges(vertex,graph);
    return size_t(std::distance(edges.first,edges.second));
}
size_t source(normal_graph::edge_descriptor edge, const normal_graph&) { return edge.first; }
size_t target(normal_graph::edge_descriptor edge, const normal_graph&) { return edge.second; }
struct normal_weights : boost::put_get_helper<double,normal_weights> {
    using key_type = normal_graph::edge_descriptor;
    using value_type = double;
    using reference = double;
    using category = boost::readable_property_map_tag;
    const normal_graph* graph;
    explicit normal_weights(const normal_graph& g) : graph(&g) {}
    double operator[](key_type edge) const {
        if (edge.first == graph->samples.size() || edge.second == graph->samples.size()) return 2.;
        return 1.-std::clamp(std::abs(graph->samples[edge.first].normal.dot(graph->samples[edge.second].normal)),0.,1.);
    }
};

struct orient_visitor : boost::default_dijkstra_visitor {
    chunked_voxel_storage* output;
    const std::vector<size_t>& predecessors;
    voxel_progress::reporter& progress;
    size_t* completed;
    orient_visitor(chunked_voxel_storage* out, const std::vector<size_t>& pred,
        voxel_progress::reporter& report, size_t& count)
        : output(out), predecessors(pred), progress(report), completed(&count) {}
    void examine_vertex(size_t vertex, const normal_graph& graph) const {
        if (vertex == graph.samples.size()) return;
        const auto& sample = graph.samples[vertex];
        packed_normal value;
        output->Get(sample.point,&value);
        bool flip;
        if (predecessors[vertex] == graph.samples.size()) {
            // Each disconnected component has an arbitrary absolute sign.
            // Choose its root's largest component positive, deterministically.
            Eigen::Index axis;
            sample.normal.cwiseAbs().maxCoeff(&axis);
            flip = sample.normal[axis]<0;
        } else {
            packed_normal parent;
            output->Get(graph.samples[predecessors[vertex]].point,&parent);
            flip = normal_vector(value).dot(normal_vector(parent))<0;
        }
        if (flip) {
            for (size_t a=0; a<3; ++a) value.nxyz_curv[a] = int16_t(-int(value.nxyz_curv[a]));
            output->Set(sample.point,&value);
        }
        progress.update(++*completed);
    }
};

class op_orient_normals : public voxel_operation {
public:
    const std::vector<argument_spec>& arg_names() const {
        static const std::vector<argument_spec> names{{true,"input","voxels"},{false,"connectedness","integer"}};
        return names;
    }
    symbol_value invoke(const scope_map& scope) const {
        auto* input=scope.get_value<chunked_voxel_storage*>("input");
        if (!input || !input->has_value_type(normal_and_curvature_t{}))
            throw std::invalid_argument("orient_normals requires a normal/curvature grid");
        const int connectedness=scope.get_value_or<int>("connectedness",26);
        if (connectedness!=6 && connectedness!=26)
            throw std::invalid_argument("orient_normals connectedness must be 6 or 26");
        normal_graph graph;
        graph.connectedness=connectedness;
        graph.extents=input->extents();
        graph.samples.reserve(input->count());
        graph.indices.reserve(input->count());
        for (const auto& point:*input) {
            packed_normal value;
            input->Get(point,&value);
            auto n=normal_vector(value);
            // Undefined normals are retained but must not join components.
            if (n.squaredNorm()==0) continue;
            if (std::any_of(value.nxyz_curv.begin(),value.nxyz_curv.begin()+3,
                    [](int16_t v) { return v==std::numeric_limits<int16_t>::min(); }))
                throw std::invalid_argument("orient_normals cannot negate INT16_MIN normal components");
            graph.indices.emplace(point,graph.samples.size());
            graph.samples.push_back({point,n.normalized()});
        }
        std::unique_ptr<chunked_voxel_storage> output(input->copy());
        const size_t count=num_vertices(graph);
        std::vector<size_t> predecessors(count);
        std::vector<double> distances(count);
        boost::typed_identity_property_map<size_t> indices;
        voxel_progress::reporter progress("spanning_forest",graph.samples.size());
        size_t completed=0;
        boost::prim_minimum_spanning_tree(graph,boost::make_iterator_property_map(predecessors.begin(),indices),
            boost::weight_map(normal_weights(graph)).vertex_index_map(indices)
            .distance_map(boost::make_iterator_property_map(distances.begin(),indices))
            .root_vertex(graph.samples.size()).visitor(orient_visitor(output.get(),predecessors,progress,completed)));
        progress.finish();
        return output.release();
    }
};

bool neighbour_position(const position& point, const position& extent, int dx, int dy, int dz, position& next) {
    const int delta[3]={dx,dy,dz};
    for (size_t a=0;a<3;++a) {
        if ((delta[a]<0 && point.get(a)<size_t(-delta[a])) ||
            (delta[a]>0 && size_t(delta[a])>=extent.get(a)-point.get(a))) return false;
        next.get(a)=point.get(a)+delta[a];
    }
    return true;
}

void require_same_grid(const chunked_voxel_storage* a, const chunked_voxel_storage* b) {
    if (!a || !b || a->voxel_size()!=b->voxel_size() ||
            !(a->origin()==b->origin()).all() || !(a->extents()==b->extents()).all())
        throw std::invalid_argument("Operation requires grids with equal origins, extents and voxel sizes");
}

// History belongs to the first-arrival breadth-first spanning tree. Visiting a
// voxel once bounds memory and prevents loops from artificially forgetting an
// axis movement. By default, the first history rejection also claims a voxel:
// later fronts cannot include it. At merges the first decision wins. This is
// deliberately not an exhaustive search over every possible history state.
class op_history_traverse : public op_traverse<chunked_voxel_storage> {
public:
    const std::vector<argument_spec>& arg_names() const {
        static const std::vector<argument_spec> names{{true,"input","voxels"},{true,"seed","voxels|string"},
            {false,"depth","length"},{false,"connectedness","integer"},{false,"type","string"},
            {false,"mode","string"},{false,"history","integer"},{false,"axis","string"},
            {false,"monotonic","string"},{false,"mark_rejected","integer"}};
        return names;
    }
    symbol_value invoke(const scope_map& scope) const {
        const auto mode=scope.get_value_or<std::string>("mode","standard");
        if (mode=="standard") {
            if (scope.has("history") || scope.has("axis") || scope.has("monotonic") || scope.has("mark_rejected"))
                throw std::invalid_argument("history, axis, monotonic and mark_rejected require traverse mode=history");
            return op_traverse<chunked_voxel_storage>::invoke(scope);
        }
        if (mode!="history") throw std::invalid_argument("traverse mode must be standard or history");
        const int history=scope.get_value_or<int>("history",32);
        const int connectedness=scope.get_value_or<int>("connectedness",6);
        if (scope.has("axis") && scope.has("monotonic"))
            throw std::invalid_argument("Specify monotonic or its legacy axis argument, not both");
        const auto axes_name=scope.has("monotonic")?scope.get_value<std::string>("monotonic"):
            scope.get_value_or<std::string>("axis","Z");
        const int monotonic=axes_name=="X"?1:axes_name=="Y"?2:axes_name=="Z"?4:axes_name=="all"?7:0;
        const int mark_rejected=scope.get_value_or<int>("mark_rejected",1);
        if (history<0 || (connectedness!=6 && connectedness!=26) || !monotonic ||
                (mark_rejected!=0 && mark_rejected!=1))
            throw std::invalid_argument("history must be nonnegative, connectedness 6 or 26, monotonic X/Y/Z/all, mark_rejected 0 or 1");
        if (scope.has("type")) throw std::invalid_argument("history traversal does not support type");
        const int depth=scope.has("depth")?scope.get_length("depth"):std::numeric_limits<int>::max();
        if (depth<0) throw std::invalid_argument("history traversal depth must be nonnegative");
        auto* input=scope.get_value<chunked_voxel_storage*>("input");
        if (!input) throw std::invalid_argument("history traversal requires a voxel grid");
        std::unique_ptr<chunked_voxel_storage> output(input->empty_copy());
        bit_t bits;
        std::unique_ptr<chunked_voxel_storage> visited(input->empty_copy_as(&bits));
        struct entry { position point; std::array<int,3> remaining; int depth; };
        std::deque<entry> queue;
        auto add=[&](const position& point,const std::array<int,3>& remaining,int distance) {
            if (visited->Get(point) || !input->Get(point)) return;
            visited->Set(point);
            voxel_value_buffer value;
            input->Get(point,value);
            output->Set(point,value);
            queue.push_back({point,remaining,distance});
        };
        if (const auto* seed=get_value_opt_<chunked_voxel_storage*>(scope.at("seed"))) {
            require_same_grid(input,*seed);
            for (const auto& p:**seed) add(p,{},0);
        } else {
            const auto name=scope.get_value<std::string>("seed");
            if (name!="minx" && name!="maxx" && name!="miny" && name!="maxy" && name!="minz" && name!="maxz")
                throw std::invalid_argument("history seed must be voxels or minx/maxx/miny/maxy/minz/maxz");
            const size_t seed_axis=name.back()-'x';
            const bool minimum=name.substr(0,3)=="min";
            position best;
            bool found=false;
            if (input->count()) {
                const auto bounds=input->bounds();
                const size_t a=(seed_axis+1)%3,b=(seed_axis+2)%3;
                const auto center=(bounds[0]+bounds[1])/size_t(2);
                best=center;
                best.get(seed_axis)=bounds[minimum?0:1].get(seed_axis);
                found=input->Get(best);
                if (!found) {
                    double nearest=std::numeric_limits<double>::infinity();
                    auto p=best;
                    for(size_t u=bounds[0].get(a);u<=bounds[1].get(a);++u)
                    for(size_t v=bounds[0].get(b);v<=bounds[1].get(b);++v) {
                        p.get(a)=u; p.get(b)=v;
                        const double du=double(u)-center.get(a),dv=double(v)-center.get(b);
                        const double distance=du*du+dv*dv;
                        if(distance<nearest && input->Get(p)) { best=p;found=true;nearest=distance; }
                    }
                }
            }
            if (found) add(best,{},0);
        }
        voxel_progress::reporter progress("history_traversal",input->count());
        size_t completed=0;
        while (!queue.empty()) {
            const auto current=queue.front(); queue.pop_front();
            progress.update(++completed);
            if (current.depth>=depth) continue;
            for (int dz=-1;dz<=1;++dz) for (int dy=-1;dy<=1;++dy) for (int dx=-1;dx<=1;++dx) {
                const int axes=(dx!=0)+(dy!=0)+(dz!=0);
                if (!axes || (connectedness==6 && axes!=1)) continue;
                const int delta[3]={dx,dy,dz};
                position next;
                if (!neighbour_position(current.point,input->extents(),dx,dy,dz,next) ||
                        visited->Get(next) || !input->Get(next)) continue;
                bool rejected=false;
                auto remaining=current.remaining;
                for (int a=0;a<3;++a) {
                    if (!(monotonic&(1<<a))) continue;
                    const int step=delta[a],previous=current.remaining[a];
                    if (step && ((step>0 && previous<0) || (step<0 && previous>0))) rejected=true;
                    remaining[a]=step ? step*history : previous>0 ? previous-1 : previous<0 ? previous+1 : 0;
                }
                if (rejected) {
                    if (mark_rejected) visited->Set(next);
                    continue;
                }
                add(next,remaining,current.depth+1);
            }
        }
        progress.finish();
        return output.release();
    }
};

struct support_offset { int x,y,z,distance2; };
std::vector<support_offset> support_offsets(int radius) {
    std::vector<support_offset> result;
    for(int z=-radius;z<=radius;++z) for(int y=-radius;y<=radius;++y) for(int x=-radius;x<=radius;++x) {
        const int distance2=x*x+y*y+z*z;
        if(distance2<=radius*radius) result.push_back({x,y,z,distance2});
    }
    std::stable_sort(result.begin(),result.end(),[](const auto& a,const auto& b) { return a.distance2<b.distance2; });
    return result;
}
Eigen::Vector3d displacement(const position& to,const position& from) {
    return Eigen::Vector3d(double(to.get(0))-double(from.get(0)),double(to.get(1))-double(from.get(1)),
        double(to.get(2))-double(from.get(2)));
}

struct surface_support {
    position point;
    Eigen::Vector3d normal, tangent=Eigen::Vector3d::Zero();
    double surface_variation, bending=0;
    uint8_t state=0; // 0: not fitted, 1: usable, 2: inconsistent/insufficient
    double residual(const Eigen::Vector3d& delta) const {
        const double height=normal.dot(delta);
        if(bending==0) return std::abs(height);
        const double along=tangent.dot(delta);
        // Exact distance to a cylinder through the anchor, evaluated without
        // constructing its potentially very distant centre (radius=1/|k|).
        const double quadratic=height*height+along*along;
        const double radial2=std::max(0.,1.+2.*bending*height+bending*bending*quadratic);
        return std::abs((2.*height+bending*quadratic)/(std::sqrt(radial2)+1.));
    }
};

class extrapolation_supports {
    std::vector<surface_support> supports_;
    std::unordered_map<position,size_t,std::hash<position>,position_equal> indices_;
    std::vector<support_offset> search_,fit_;
    position extent_;
    double tolerance_,normal_tolerance_,fit_error_,planar_variation_;
    int minimum_;

    void fit(size_t index) {
        auto& anchor=supports_[index];
        if(anchor.state) return;
        anchor.state=2;
        if(anchor.surface_variation<=planar_variation_) { anchor.state=1;return; }
        const Eigen::Vector3d t0=anchor.normal.unitOrthogonal(),t1=anchor.normal.cross(t0);
        Eigen::Matrix2d moments=Eigen::Matrix2d::Zero(),cross=Eigen::Matrix2d::Zero();
        struct observation { Eigen::Vector2d point,normal; Eigen::Vector3d delta; };
        std::vector<observation> observations;
        for(const auto& offset:fit_) {
            position p;
            if(!offset.distance2 || !neighbour_position(anchor.point,extent_,offset.x,offset.y,offset.z,p)) continue;
            const auto found=indices_.find(p);
            if(found==indices_.end()) continue;
            Eigen::Vector3d n=supports_[found->second].normal;
            if(n.dot(anchor.normal)<0) n=-n;
            if((n-anchor.normal).norm()>normal_tolerance_) continue;
            const Eigen::Vector3d delta=displacement(p,anchor.point),dn=n-anchor.normal;
            const Eigen::Vector2d uv(t0.dot(delta),t1.dot(delta)),change(t0.dot(dn),t1.dot(dn));
            moments.noalias()+=uv*uv.transpose();
            cross.noalias()+=change*uv.transpose();
            observations.push_back({uv,change,delta});
        }
        if(observations.size()<size_t(std::max(6,minimum_))) return;
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> spread(moments);
        if(spread.info()!=Eigen::Success || spread.eigenvalues()[0]<=1e-8) return;
        const Eigen::Matrix2d derivative=cross*moments.inverse();
        const Eigen::Matrix2d symmetric=(derivative+derivative.transpose())*.5;
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> principal(symmetric);
        if(principal.info()!=Eigen::Success) return;
        const int major=std::abs(principal.eigenvalues()[0])>std::abs(principal.eigenvalues()[1])?0:1;
        const double k=principal.eigenvalues()[major],minor=principal.eigenvalues()[1-major];
        // Constant cylindrical curvature has one bending direction. Reject
        // saddles/corners rather than extending an arbitrary quadratic patch.
        if(std::abs(minor)>std::max(.002,.35*std::abs(k))) return;
        const Eigen::Vector2d direction=principal.eigenvectors().col(major);
        anchor.tangent=t0*direction[0]+t1*direction[1];
        anchor.bending=std::abs(k)<1e-6?0.:k;
        double normal_error=0,position_error=0;
        for(const auto& observation:observations) {
            const Eigen::Vector2d predicted=anchor.bending*direction*direction.dot(observation.point);
            normal_error+=(predicted-observation.normal).squaredNorm();
            const double residual=anchor.residual(observation.delta);
            position_error+=residual*residual;
        }
        if(std::sqrt(normal_error/observations.size())>fit_error_ ||
                std::sqrt(position_error/observations.size())>tolerance_) return;
        anchor.state=1;
    }
public:
    extrapolation_supports(chunked_voxel_storage* seed,int radius,int fit_radius,double tolerance,
            double normal_tolerance,double fit_error,double max_curvature,double planar_variation,int minimum)
        : search_(support_offsets(radius)),fit_(support_offsets(fit_radius)),extent_(seed->extents()),
          tolerance_(tolerance),normal_tolerance_(normal_tolerance),fit_error_(fit_error),
          planar_variation_(planar_variation),minimum_(minimum) {
        supports_.reserve(seed->count()); indices_.reserve(seed->count());
        for(const auto& point:*seed) {
            packed_normal value;
            seed->Get(point,&value);
            const Eigen::Vector3d n=normal_vector(value);
            const double variation=double(value.nxyz_curv[3])/32766.;
            if(n.squaredNorm()==0 || variation<0 || variation>max_curvature) continue;
            indices_.emplace(point,supports_.size());
            supports_.push_back({point,n.normalized(),Eigen::Vector3d::Zero(),variation});
        }
    }
    bool accepts(const position& point) {
        int votes=0;
        for(const auto& offset:search_) {
            position anchor_point;
            if(!neighbour_position(point,extent_,offset.x,offset.y,offset.z,anchor_point)) continue;
            const auto found=indices_.find(anchor_point);
            if(found==indices_.end()) continue;
            fit(found->second);
            const auto& anchor=supports_[found->second];
            if(anchor.state==1 && anchor.residual(displacement(point,anchor.point))<=tolerance_+1e-9 && ++votes>=minimum_)
                return true;
        }
        return false;
    }
};

class op_extrapolate : public voxel_operation {
public:
    const std::vector<argument_spec>& arg_names() const {
        static const std::vector<argument_spec> names{{true,"seed","voxels"},{true,"domain","voxels"},
            {false,"radius","length"},{false,"fit_radius","length"},{false,"tolerance","length"},
            {false,"max_curvature","real"},{false,"planar_curvature","real"},
            {false,"normal_tolerance","real"},{false,"fit_error","real"},
            {false,"min_support","integer"},{false,"connectedness","integer"}};
        return names;
    }
    symbol_value invoke(const scope_map& scope) const {
        auto* seed=scope.get_value<chunked_voxel_storage*>("seed");
        auto* domain=scope.get_value<chunked_voxel_storage*>("domain");
        require_same_grid(seed,domain);
        if(!seed->has_value_type(normal_and_curvature_t{}))
            throw std::invalid_argument("extrapolate seed must contain normals and curvature");
        // Distances are in voxels internally; real-valued length arguments use
        // physical units, consistently with the other voxec length parameters.
        auto length_in_voxels=[&](const std::string& name,double fallback) {
            if(!scope.has(name)) return fallback;
            if(const auto* integer=get_value_opt_<int>(scope.at(name))) return double(*integer);
            return scope.get_value<double>(name)/domain->voxel_size();
        };
        auto radius_in_voxels=[&](const std::string& name,int fallback) {
            const double value=length_in_voxels(name,fallback);
            if(!std::isfinite(value) || value<=0 || value>64)
                throw std::invalid_argument("extrapolate radii must be 1..64 voxels");
            return int(std::ceil(value));
        };
        const int radius=radius_in_voxels("radius",6);
        const int fit_radius=radius_in_voxels("fit_radius",std::min(radius,3));
        const double tolerance=length_in_voxels("tolerance",.55);
        const double max_curvature=scope.get_value_or<double>("max_curvature",.05);
        const double planar_curvature=scope.get_value_or<double>("planar_curvature",.0005);
        const double normal_tolerance=scope.get_value_or<double>("normal_tolerance",.35);
        const double fit_error=scope.get_value_or<double>("fit_error",.08);
        const int minimum=scope.get_value_or<int>("min_support",3);
        const int connectedness=scope.get_value_or<int>("connectedness",26);
        if(radius<1 || radius>64 || fit_radius<1 || fit_radius>64 || minimum<1 ||
                (connectedness!=6 && connectedness!=26))
            throw std::invalid_argument("extrapolate radii must be 1..64 voxels, min_support positive, connectedness 6 or 26");
        for(double value:{tolerance,max_curvature,planar_curvature,normal_tolerance,fit_error})
            if(!std::isfinite(value) || value<0)
                throw std::invalid_argument("extrapolate thresholds must be finite and nonnegative");
        if(max_curvature>1 || planar_curvature>max_curvature || normal_tolerance>1 || fit_error>1)
            throw std::invalid_argument("extrapolate curvature/normal thresholds must be <= 1 and planar_curvature <= max_curvature");
        // PCA surface variation is NOT inverse radius. For nonplanar anchors,
        // fit the change in nearby, sign-aligned seed normals to obtain the
        // cylindrical bending rate in inverse voxels.
        extrapolation_supports supports(seed,radius,fit_radius,tolerance,normal_tolerance,fit_error,
            max_curvature,planar_curvature,minimum);
        bit_t bits;
        std::unique_ptr<chunked_voxel_storage> output(domain->empty_copy()),examined(domain->empty_copy_as(&bits));
        std::deque<position> queue;
        auto include=[&](const position& point) {
            voxel_value_buffer value;
            domain->Get(point,value); output->Set(point,value);
            examined->Set(point); queue.push_back(point);
        };
        for(const auto& point:*seed) {
            if(!domain->Get(point)) throw std::invalid_argument("extrapolate seed must be a subset of domain");
            include(point);
        }
        voxel_progress::reporter progress("extrapolation",domain->count());
        size_t completed=0;
        while(!queue.empty()) {
            const auto current=queue.front(); queue.pop_front();
            progress.update(++completed);
            for(int dz=-1;dz<=1;++dz) for(int dy=-1;dy<=1;++dy) for(int dx=-1;dx<=1;++dx) {
                const int axes=(dx!=0)+(dy!=0)+(dz!=0);
                if(!axes || (connectedness==6 && axes!=1)) continue;
                position point;
                if(!neighbour_position(current,domain->extents(),dx,dy,dz,point) ||
                        examined->Get(point) || !domain->Get(point)) continue;
                examined->Set(point);
                // Only immutable original seeds support growth: newly accepted
                // points cannot drift off a facade by supporting each other.
                if(supports.accepts(point)) include(point);
            }
        }
        progress.finish();
        return output.release();
    }
};
} // namespace voxec_surfaces

voxel_operation_map::map_t& voxel_operation_map::map() {
	static voxel_operation_map::map_t m;
	static bool initialized = false;
	if (!initialized) {
#ifdef WITH_IFC
		m.insert(std::make_pair(std::string("parse"), &instantiate<op_parse_ifc_file<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("create_geometry"), &instantiate<op_create_geometry<chunked_voxel_storage>>));
#endif
#ifdef WITH_OCCT
		m.insert(std::make_pair(std::string("voxelize"), &instantiate<op_voxelize<chunked_voxel_storage>>));
#endif
		m.insert(std::make_pair(std::string("voxelize_indexed"), &instantiate<op_voxelize_indexed<chunked_voxel_storage>>));
        m.insert(std::make_pair(std::string("hierarchical_traversal_indexed"), &instantiate<op_hierarchical_traversal_indexed<chunked_voxel_storage>>));
		// m.insert(std::make_pair(std::string("voxelize_ids"), &instantiate<op_voxelize_ids<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("fill_gaps"), &instantiate<op_fill_gaps<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("offset"), &instantiate<op_offset<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("offset_xy"), &instantiate<op_offset_xy<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("outmost"), &instantiate<op_outmost<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("count"), &instantiate<op_count<chunked_voxel_storage>>));
        m.insert(std::make_pair(std::string("estimate_surface_area"), &instantiate<op_estimate_surface_area>));
		m.insert(std::make_pair(std::string("volume"), &instantiate<op_volume<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("volume2"), &instantiate<op_volume_2<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("exterior"), &instantiate<op_volume_inverted<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("invert"), &instantiate<op_invert<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("copy"), &instantiate<op_copy<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("fill_volume"), &instantiate<op_fill_volume<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("union"), &instantiate<op_union<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("subtract"), &instantiate<op_subtract<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("intersect"), &instantiate<op_intersect<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("shift"), &instantiate<op_shift<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("sweep"), &instantiate<op_sweep<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("traverse"), &instantiate<voxec_surfaces::op_history_traverse>));
#ifdef WITH_OCCT
        m.insert(std::make_pair(std::string("hierarchical_traversal"), &instantiate<op_hierarchical_traversal<chunked_voxel_storage>>));
#endif
		m.insert(std::make_pair(std::string("constant_like"), &instantiate<op_constant_like<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("resample"), &instantiate<op_resample<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("collapse"), &instantiate<op_collapse<chunked_voxel_storage>>));
        m.insert(std::make_pair(std::string("project"), &instantiate<op_project>));
        m.insert(std::make_pair(std::string("filter"), &instantiate<op_filter>));
        m.insert(std::make_pair(std::string("eigen_value"), &instantiate<op_normal_estimate<chunked_voxel_storage,true>>));
        m.insert(std::make_pair(std::string("extract_scalar"), &instantiate<op_extract_scalar>));
        m.insert(std::make_pair(std::string("elemwise_add"), &instantiate<op_elemwise<'+'>>));
        m.insert(std::make_pair(std::string("elemwise_subtract"), &instantiate<op_elemwise<'-'>>));
        m.insert(std::make_pair(std::string("elemwise_multiply"), &instantiate<op_elemwise<'*'>>));
        m.insert(std::make_pair(std::string("elemwise_multiple"), &instantiate<op_elemwise<'*'>>));
        m.insert(std::make_pair(std::string("elemwise_divide"), &instantiate<op_elemwise<'/'>>));

        m.insert(std::make_pair(std::string("filter_normal"), &instantiate<op_filter_normal>));
		m.insert(std::make_pair(std::string("collapse_count"), &instantiate<op_collapse_count<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("print_components"), &instantiate<op_print_components<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("count_components"), &instantiate<op_count_components<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("label_components"), &instantiate<op_label_components<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("print_values"), &instantiate<op_print_values<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("describe_components"), &instantiate<op_describe_components<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("describe_group_by"), &instantiate<op_describe_group_by<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("keep_components"), &instantiate<op_keep_components<chunked_voxel_storage>>));
#ifdef WITH_OCCT
		m.insert(std::make_pair(std::string("dump_surfaces"), &instantiate<op_dump_surfaces<chunked_voxel_storage>>));
#endif
		m.insert(std::make_pair(std::string("json_stats"), &instantiate<op_json_stats<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("greater_than"), &instantiate<op_greater<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("less_than"), &instantiate<op_less<chunked_voxel_storage>>));
#ifdef WITH_IFC
		m.insert(std::make_pair(std::string("export_ifc"), &instantiate<op_export_ifc<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("export_json"), &instantiate<op_export_elements<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("filter_attributes"), &instantiate<op_create_attr_filter<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("filter_properties"), &instantiate<op_create_prop_filter<chunked_voxel_storage>>));
#endif
		m.insert(std::make_pair(std::string("zeros"), &instantiate<op_zeros<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("plane"), &instantiate<op_plane<>>));
		m.insert(std::make_pair(std::string("halfspace"), &instantiate<op_plane<1>>));
		m.insert(std::make_pair(std::string("mesh"), &instantiate<op_mesh<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("export_csv"), &instantiate<op_export_csv<>>));
		m.insert(std::make_pair(std::string("export_point_cloud"), &instantiate<op_export_csv<1>>));
#ifdef WITH_OCCT
		m.insert(std::make_pair(std::string("local_sweep"), &instantiate<op_local_sweep<0>>));
#endif
#ifdef WITH_OCCT
		m.insert(std::make_pair(std::string("local_move"), &instantiate<op_local_sweep<1>>));
#endif
		m.insert(std::make_pair(std::string("repeat_slice"), &instantiate<op_repeat_slice<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("component_foreach"), &instantiate<op_component_foreach<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("normal_estimate"), &instantiate<op_normal_estimate<chunked_voxel_storage>>));
        m.insert(std::make_pair(std::string("orient_normals"), &instantiate<voxec_surfaces::op_orient_normals>));
        m.insert(std::make_pair(std::string("extrapolate"), &instantiate<voxec_surfaces::op_extrapolate>));
		m.insert(std::make_pair(std::string("dimensionality_estimate"), &instantiate<op_dimensionality_estimate<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("segment"), &instantiate<op_segment<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("keep_neighbours"), &instantiate<op_keep_neighbours<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("count_neighbours"), &instantiate<op_count_neighbours<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("free"), &instantiate<op_free<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("assert"), &instantiate<op_assert<chunked_voxel_storage>>));
		m.insert(std::make_pair(std::string("set"), &instantiate<op_set<chunked_voxel_storage>>));

		initialized = true;
	}
	return m;
}

std::ostream& operator<<(std::ostream& a, const std::vector<std::string>& b) {
	a << "{";
	bool first = true;
	for (auto& v : b) {
		if (!first) {
			a << ",";
		}
		first = false;
		a << v;
	}
	a << "}";
	return a;
}

std::ostream& operator<<(std::ostream& a, const boost::variant<double, int, std::string, std::vector<std::string>>& b) {
	// @todo must be a better way
	switch (b.which()) {
	case 0:
		a << boost::get<double>(b);
		break;
	case 1:
		a << boost::get<int>(b);
		break;
	case 2:
		a << boost::get<std::string>(b);
		break;
	case 3:
		a << boost::get<std::vector<std::string>>(b);
		break;
	default:
		break;
	}
	return a;
}

std::ostream& operator<<(std::ostream& a, const function_call_type& b) {
	a << boost::fusion::at_c<0>(b) << "(";
	bool first = true;
	for (auto& arg : boost::fusion::at_c<1>(b)) {
		if (!first) {
			a << ",";
		}
		first = false;
		if (arg.has_keyword()) {
			a << *boost::fusion::at_c<0>(arg) << "=";
		}
		a << boost::fusion::at_c<1>(arg);
	}
	a << ")";
	return a;
}

std::ostream& operator<<(std::ostream& a, const statement_type& b) {
	std::string assignee = boost::fusion::at_c<0>(b);
	if (assignee.size()) {
		a << assignee << " = ";
	}
	a << boost::fusion::at_c<1>(b);
	return a;
}

class log_visitor {
private:
	json_logger::meta_value v_;
public:
	const json_logger::meta_value& value() const { return v_; }

	typedef void result_type;

	void operator()(const boost::blank&) {
		v_ = std::string("void");
	}

	void operator()(int v) {
		v_ = (long) v;
	}

	void operator()(double v) {
		v_ = v;
	}

	void operator()(const std::string& v) {
		if (v.at(0) == '"') {
			v_ = v.substr(1, v.size() - 2);
		}
		else {
			v_ = v;
		}
	}

	void operator()(const function_arg_value_type& v) {
		v.apply_visitor(*this);
	}

	void operator()(filtered_files_t const v) {	}

	void operator()(geometry_collection_t* const v) { }

	void operator()(chunked_voxel_storage* const v) { }
	void operator()(const binary_buffer& v) { v_=std::string("buffer: ")+std::to_string(v.second ? v.second->size() : 0)+" bytes"; }
};

template <typename T, typename U, typename Ts, typename Us>
class assigner {
	Ts& ts_;
	Us& us_;

public:
	assigner(Ts& ts, Us& us)
		: ts_(ts)
		, us_(us)
	{}

	void operator()(const T& t) {
		ts_.push_back(t);
	}

	void operator()(const U& u) {
		// @nb overwritten on purpose
		us_[u.name()] = u;
	}
};

void map_arguments(const std::vector<std::string> parameters, scope_map& context, const std::vector<function_arg_type>& args) {

	// @todo revisit the similarities with voxel_operation_runner

	bool has_keyword = false;
	std::map<std::string, function_arg_value_type> function_values;
	size_t position = 0;

	for (auto& arg : args) {
		if (has_keyword && !arg.has_keyword()) {
			throw std::runtime_error("Keyword argument supplied after positional argument");
		}
		has_keyword = arg.has_keyword();
		if (has_keyword) {
			if (function_values.find(*arg.keyword()) != function_values.end()) {
				throw std::runtime_error("Value for " + *arg.keyword() + "supplied multiple times");
			}
			function_values[*arg.keyword()] = arg.value();
		}
		else {
			if (position >= parameters.size()) {
				throw std::runtime_error("Too many positional arguments");
			}
			function_values[parameters[position]] = arg.value();
		}
		position++;
	}

	for (auto& pname : parameters) {
		if (function_values.find(pname) == function_values.end()) {
			throw std::runtime_error("No value supplied for " + pname);
		}

		symbol_value_assignment_visitor v(&context[pname], "*", context);
		function_values[pname].apply_visitor(v);
	}

	for (auto& arg : args) {
		if (arg.has_keyword() && context.find(*arg.keyword()) == context.end()) {
			throw std::runtime_error("Keyword argument " + *arg.keyword() + " unused");
		}
	}
}

void execute_statements(scope_map& context, const std::map<std::string, function_def_type>& functions, const std::vector<statement_type>& statements, bool silent, std::unique_ptr<application_progress>& ap, std::function<void(float)> apfn, std::string prefix="", bool no_vox=false, bool with_pointcloud=false) {
	size_t n = 0;

	long HAS_VOXELS = boost::mpl::distance<
		boost::mpl::begin<symbol_value::types>::type,
		boost::mpl::find<symbol_value::types, chunked_voxel_storage*>::type
	>::type::value;

	for (auto it = statements.begin(); it != statements.end(); ++it) {
		auto& st = *it;
		// const bool is_last = it == --statements.end();

		auto statement_string = boost::lexical_cast<std::string>(st);

		json_logger::message(json_logger::LOG_NOTICE, "executing {statement}", {
			{"statement", {{"text", statement_string}, {"prefix", prefix}, {"index", (long)n}}}
			});

		auto fnit = functions.find(st.call().name());
		if (fnit != functions.end()) {
			auto context_copy = context;
			// @todo needs to be set or does (inherited?) assignment op take care of this?
			context_copy.functions = context.functions;

			map_arguments(
				fnit->second.args(),
				context_copy,
				st.call().args()
			);
			std::unique_ptr<application_progress> ap_unused;
			execute_statements(
				context_copy,
				functions,
				fnit->second.statements(),
				silent,
				ap_unused,
				[](float) {},
				boost::lexical_cast<std::string>(n) + ".",
				no_vox,
				with_pointcloud
			);
			if (context_copy.find(fnit->second.result_identifier()) == context_copy.end()) {
				throw scope_map::not_in_scope("Undefined variable " + fnit->second.result_identifier());
			}
			context[st.assignee()] = context_copy[fnit->second.result_identifier()];
		} else {
			voxel_operation_runner op(st);
			op.application_progress_callback = apfn;
			op.silent = silent;
			context[st.assignee()] = op.run(st, context);
		}	

		if (context[st.assignee()].which() == HAS_VOXELS) {
			auto voxels = boost::get<chunked_voxel_storage*>(context[st.assignee()]);
			
			if (!no_vox) {
				voxel_writer w;
				w.SetVoxels(voxels);
				w.Write(prefix + boost::lexical_cast<std::string>(n) + ".vox");
			}

			if (with_pointcloud) {
				export_csv_or_obj(1, voxels, st.assignee() + ".obj");
			}

			/*
			// @nb automatic meshing of last operand output no longer supported
			if (with_mesh && is_last) {
				std::string ofn = boost::lexical_cast<std::string>(n) + ".obj";
				std::ofstream ofs(ofn.c_str());
				(voxels)->obj_export(ofs);
			}
			*/

			if (voxels) {
				json_logger::message(json_logger::LOG_NOTICE, "storing {value} in {variable}", {
					{"variable", {{"name", st.assignee()}}},
					{"statement", {{"prefix", prefix}, {"index", (long)n}}},
					{"value", dump_info(voxels)},
					});
			}
		}

		if (ap) {
			ap->finished();
		}

		n++;
	}

	if (statements.size()) {
		log_visitor v;
		context[statements.back().assignee()].apply_visitor(v);

		std::string msg = prefix.empty()
			? std::string("script finished with {variable}")
			: std::string("function finished with {variable}");

		json_logger::message(json_logger::LOG_NOTICE, msg, {
				{"variable", {{"value", v.value()}}},
			});
	}
	else {
		json_logger::message(json_logger::LOG_WARNING, "no operations in input", {});
	}
}

scope_map run(const std::vector<statement_or_function_def>& statements_and_functions, double size, size_t threads, size_t chunk_size, bool with_mesh, bool with_progress_on_cout, bool no_vox, bool with_pointcloud, const std::string& voxelizer, const std::string& backend, int device) {
	scope_map context;
    const auto selected = select_voxelizer(voxelizer, backend, device);
    if (selected.execution_mode == voxelizer_execution_mode::two_pass) require_triangle_voxelizer(selected.backend);
    context["EXECUTION_MODE"] = function_arg_value_type(voxelizer);
    context["VOXEL_BACKEND"] = function_arg_value_type(backend);
    context["VOXEL_DEVICE"] = device;

	std::unique_ptr<progress_bar> pb;
	std::unique_ptr<application_progress> ap;
	std::function<void(float)> pfn = [&pb](float f) { (*pb)(f); };
	std::function<void(float)> apfn = [&ap](float f) { (*ap)(f); };
	if (with_progress_on_cout) {
		pb = std::make_unique<progress_bar>(std::cout, progress_bar::DOTS);
	}
	else {
		pb = std::make_unique<progress_bar>(std::cout);
	}

	// split into statements and function calls
	std::vector<statement_type> statements;
	std::map<std::string, function_def_type> functions;

	assigner<
		statement_type,
		function_def_type,
		decltype(statements),
		decltype(functions)> vis(
			statements,
			functions
		);

	std::for_each(statements_and_functions.begin(), statements_and_functions.end(), boost::apply_visitor(vis));

	std::vector<float> estimates(statements.size(), 1.f);
	ap = std::make_unique<application_progress>(estimates, pfn);

	function_arg_value_type threads_ = (int)threads;
	context["THREADS"] = threads_;

	function_arg_value_type chunk_size_ = (int)chunk_size;
	context["CHUNKSIZE"] = chunk_size_;

	function_arg_value_type vsize_ = size;
	context["VOXELSIZE"] = vsize_;

	// @todo not very clean, but pass to context so that op_component_foreach can invoke them.
	//       functions should probably just be stored in scope_map as first-class citizens?
	context.functions = &functions;

	execute_statements(context, functions, statements, with_progress_on_cout, ap, apfn, "", no_vox, with_pointcloud);

	return context;
}

void invoke_function_by_name(scope_map& context, const std::string& function_name) {
	auto& functions = *context.functions;

	auto fnit = functions.find(function_name);
	if (fnit == functions.end()) {
		throw scope_map::not_in_scope("Undefined function " + function_name);
	}

	std::random_device rng;
	std::uniform_int_distribution<short> index_dist('A', 'Z');
	std::string exec_id;
	exec_id.reserve(8);
	for (int i = 0; i < 7; ++i) {
		exec_id.push_back((std::string::value_type)index_dist(rng));
	}
	exec_id.push_back('.');

	std::unique_ptr<application_progress> ap_unused;
	execute_statements(
		context,
		functions,
		fnit->second.statements(),
		true, /* @todo silent */
		ap_unused,
		[](float) {},
		exec_id
	);
}

size_t padding_ = 32;
namespace {
    bool site_local_placement_ = false;
    bool building_local_placement_ = false;
    bool site_local_translation_ = false;
    bool building_local_translation_ = false;
}
void set_local_placements(bool site_local, bool building_local) {
    site_local_placement_ = site_local;
    building_local_placement_ = building_local;
}
bool get_site_local_placement() { return site_local_placement_; }
bool get_building_local_placement() { return building_local_placement_; }
void set_local_translations(bool site_local, bool building_local) {
    site_local_translation_ = site_local;
    building_local_translation_ = building_local;
}
bool get_site_local_translation() { return site_local_translation_; }
bool get_building_local_translation() { return building_local_translation_; }
size_t get_padding() {
	return padding_;
}
void set_padding(size_t v) {
	padding_ = v;
}
