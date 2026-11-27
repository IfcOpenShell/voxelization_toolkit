#define BOOST_DLL_USE_STD_FS
#include <boost/dll/shared_library.hpp>
#include <boost/dll/runtime_symbol_info.hpp>
#include "triangle_backend.h"
#include "backend_plugin.h"
#include <cstdlib>
#include <filesystem>
#include <stdexcept>
namespace {
const int module_anchor = 0;
bool valid_api(const voxel_backend_api* api) {
    return api && api->version == VOXEL_BACKEND_ABI && api->size >= sizeof(voxel_backend_api)
        && api->create && api->destroy && api->coarse && api->prepare && api->detailed;
}
std::filesystem::path plugin_path() {
    const auto override_path = std::getenv("VOXEL_BACKEND_PATH");
    // Search one explicit directory, never the process working directory or PATH.
    auto directory = override_path && *override_path ? std::filesystem::path(override_path)
        : boost::dll::symbol_location(module_anchor).parent_path();
    return directory / "voxel_backend_cuda";
}
class plugin_backend final : public triangle_backend {
    // Loaded before context creation and unloaded after context destruction.
    boost::dll::shared_library library_;
    const voxel_backend_api* api_ = nullptr;
    void* context_ = nullptr;
    char error_[1024] = {};
    void check(int status) {
        error_[sizeof(error_)-1] = 0;
        if (status) throw std::runtime_error(std::string("CUDA plugin: ") + error_);
    }
public:
    explicit plugin_backend(int device) : library_(plugin_path(), boost::dll::load_mode::append_decorations) {
        auto& entry = library_.get<const voxel_backend_api*(uint32_t)>("voxel_backend_get_api");
        api_ = entry(VOXEL_BACKEND_ABI);
        if (!valid_api(api_))
            throw std::runtime_error("Incompatible CUDA plugin ABI");
        check(api_->create(device,&context_,error_,sizeof(error_)));
        if (!context_) throw std::runtime_error("CUDA plugin returned an empty context");
    }
    ~plugin_backend() override { if (context_) api_->destroy(context_); }
    void coarse(const std::vector<double>& t,const std::vector<int>& ids,
        const std::vector<int>& origins,int cs,double eps,std::vector<unsigned char>& out) override {
        check(api_->coarse(context_,t.data(),t.size(),ids.data(),ids.size(),origins.data(),cs,eps,
            out.data(),error_,sizeof(error_)));
    }
    void prepare_details(const std::vector<int>& ids) override {
        check(api_->prepare(context_,ids.data(),ids.size(),error_,sizeof(error_)));
    }
    void detailed(const std::vector<int>& offsets,const std::vector<int>& origins,
        int cs,double eps,std::vector<unsigned char>& out) override {
        check(api_->detailed(context_,offsets.data(),offsets.size(),origins.data(),cs,eps,
            out.data(),out.size(),error_,sizeof(error_)));
    }
};
}
bool cuda_plugin_available() {
    // Availability means loadable with a compatible ABI, not a usable device.
    try {
        boost::dll::shared_library library(plugin_path(),boost::dll::load_mode::append_decorations);
        auto api=library.get<const voxel_backend_api*(uint32_t)>("voxel_backend_get_api")(VOXEL_BACKEND_ABI);
        return valid_api(api);
    } catch (...) { return false; }
}
std::unique_ptr<triangle_backend> make_plugin_backend(int device) {
    return std::make_unique<plugin_backend>(device);
}
