#ifndef VOXEC_H
#define VOXEC_H
#include "voxel_features.h"

#include <functional>
#include <regex>
#include <locale>
#include <codecvt>
#include <memory>
#include <Eigen/Dense>
#include "normal_estimation.h"
#include "segmentation.h"

#ifdef WITH_IFC
#include <ifcgeom/iterator.h>
#include <ifcgeom/kernels/opencascade/opencascade_conversion_result.h>
#include <ifcgeom/kernels/opencascade/opencascade_kernel.h>

#include <ifcparse/file.h>
#include <filesystem>

// #define OLD_GROUP_BY

using instance_filter_t = std::function<bool(const express::entity&)>;

struct filtered_files_t {
	std::vector<ifcopenshell::file*> files;
	instance_filter_t filter;
};
#else
namespace ifcopenshell { class file; }

struct filtered_files_t {};
#endif

#include "voxelfile.h"
#include "processor.h"
#include "hierarchical_traversal.h"
#include "indexed_geometry.h"
#include "storage.h"
#include "writer.h"
#include "triangle_voxelizer.h"
#include "offset.h"
#include "fill_gaps.h"
#include "traversal.h"
#include "json_logger.h"

#ifdef WITH_OCCT
#include <Bnd_Box.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp_Face.hxx>
#include <BRep_Builder.hxx>
#include <BRepTools.hxx>
#include <ProjLib.hxx>
#include <TopExp_Explorer.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeHalfSpace.hxx>

#endif // WITH_OCCT

#include <set>
#include <map>
#include <exception>
#include <functional>

#include <boost/variant/apply_visitor.hpp>
#include <boost/tokenizer.hpp>
#include <boost/range/iterator_range.hpp>

#ifdef WIN32
#define DIRSEP "\\"
#else
#define DIRSEP "/"
#endif

size_t get_padding();
void set_padding(size_t);
void set_local_placements(bool site_local, bool building_local);
bool get_site_local_placement();
bool get_building_local_placement();
void set_local_translations(bool site_local, bool building_local);
bool get_site_local_translation();
bool get_building_local_translation();

typedef boost::variant<boost::blank, filtered_files_t, geometry_collection_t*, chunked_voxel_storage*, function_arg_value_type, binary_buffer> symbol_value;

class voxel_operation_entry;

class assertion_error : public std::runtime_error {
	using std::runtime_error::runtime_error;
};

namespace {
	template <typename T>
	typename std::enable_if<boost::mpl::contains<symbol_value::types, T>::type::value, const T&>::type
		get_value_(const symbol_value& v) {
		return boost::get<T>(v);
	}

	template <typename T>
	typename std::enable_if<boost::mpl::contains<function_arg_value_type::types, T>::type::value, const T&>::type
		get_value_(const symbol_value& v) {
		return boost::get<T>(boost::get<function_arg_value_type>(v));
	}

	template <typename T>
	typename std::enable_if<boost::mpl::contains<symbol_value::types, T>::type::value, const T*>::type
		get_value_opt_(const symbol_value& v) {
		return boost::get<T>(&v);
	}

	template <typename T>
	typename std::enable_if<boost::mpl::contains<function_arg_value_type::types, T>::type::value, const T*>::type
		get_value_opt_(const symbol_value& v) {
		// @todo?
		return boost::get<T>(boost::get<function_arg_value_type>(&v));
	}
}

class scope_map : public std::map<std::string, symbol_value> {
public:
	const std::map<std::string, function_def_type>* functions;

	class not_in_scope : public std::runtime_error {
		using std::runtime_error::runtime_error;
	};

	class value_error : public std::runtime_error {
		using std::runtime_error::runtime_error;
	};

	template <typename T>
	const T& get_value_or(const std::string& symbol, const T& default_value) const {
		auto it = find(symbol);
		if (it == end()) {
			return default_value;
		}
		return get_value_<T>(it->second);
	}

	template <typename T>
	const T& get_value(const std::string& symbol) const {
		auto it = find(symbol);
		if (it == end()) {
			throw not_in_scope("Undefined variable " + symbol);
		}
		try {
			return get_value_<T>(it->second);
		} catch (boost::bad_get&) {
			throw value_error(std::string("Expected ") + typeid(T).name() + " got type index " + std::to_string(it->second.which()));
		}
	}

	const int get_length(const std::string& symbol) const {
		auto it = find(symbol);
		if (it == end()) {
			throw not_in_scope("Undefined variable " + symbol);
		}
		try {
			return get_value_<int>(it->second);
		} catch (boost::bad_get&) {
			return std::ceil(get_value_<double>(it->second) / get_value<double>("VOXELSIZE"));
		}
	}

	const double get_length_f(const std::string& symbol) const {
		auto it = find(symbol);
		if (it == end()) {
			throw not_in_scope("Undefined variable " + symbol);
		}
		try {
			return get_value_<double>(it->second);
		} catch (boost::bad_get&) {
			return std::ceil(get_value_<int>(it->second) * get_value<double>("VOXELSIZE"));
		}
	}

	bool has(const std::string& symbol) const {
		auto it = find(symbol);
		return it != end();
	}
};

struct voxel_operation_map {
public:
	typedef std::map<std::string, std::function<voxel_operation_entry*()> > map_t;

	static map_t& map();

	static voxel_operation_entry* create(const std::string& s) {
		auto it = map().find(s);
		if (it == map().end()) {
			throw std::runtime_error("No operation named " + s);
		}
		return it->second();
	}
};

struct argument_spec {
	bool required;
	std::string name;
	std::string type;
    std::string alias_for;
};

inline std::vector<argument_spec> expand_length_arguments(std::vector<argument_spec> specs) {
    std::set<std::string> names;
    for(const auto& spec:specs)
        if(!names.insert(spec.name).second) throw std::logic_error("Duplicate argument specification: "+spec.name);
    std::vector<argument_spec> aliases;
    for(auto& spec:specs) {
        if(spec.type!="length") continue;
        spec.type="integer|real";
        for(const auto suffix:{'i','f'}) {
            const auto name=spec.name+suffix;
            if(!names.insert(name).second) throw std::logic_error("Length alias collides with argument: "+name);
            aliases.push_back({false,name,suffix=='i'?"integer":"real",spec.name});
        }
    }
    specs.insert(specs.end(),aliases.begin(),aliases.end());
    return specs;
}

class voxel_operation {
public:
	boost::optional<std::function<void(float)>> application_progress_callback;
	bool silent = false;

	bool catch_all() const {
		return false;
	}
	bool only_local() const {
		return false;
	}

};

// The interpreter looks up a command name once. The callable invokes a concrete
// command type; neither commands nor storage have virtual methods.
class voxel_operation_entry : public voxel_operation {
    std::vector<argument_spec> arguments_;
    bool catch_all_, only_local_;
    std::function<symbol_value(const scope_map&, const voxel_operation&)> invoke_;
public:
    template <typename Operation>
    explicit voxel_operation_entry(Operation op)
        : arguments_(expand_length_arguments(op.arg_names())), catch_all_(op.catch_all()), only_local_(op.only_local()),
          invoke_([](const scope_map& scope, const voxel_operation& options) {
              Operation command;
              command.application_progress_callback = options.application_progress_callback;
              command.silent = options.silent;
              return command.invoke(scope);
          }) {}
    const std::vector<argument_spec>& arg_names() const { return arguments_; }
    bool catch_all() const { return catch_all_; }
    bool only_local() const { return only_local_; }
    template<class Values>
    bool argument_supplied(const argument_spec& spec,const Values& values) const {
        if(values.find(spec.name)!=values.end()) return true;
        for(const auto& alias:arguments_)
            if(alias.alias_for==spec.name && values.find(alias.name)!=values.end()) return true;
        return false;
    }
    bool is_argument_alias(const std::string& name) const {
        for(const auto& spec:arguments_) if(spec.name==name) return !spec.alias_for.empty();
        return false;
    }
    void normalize_arguments(scope_map& scope) const {
        for(const auto& spec:arguments_) {
            if(spec.alias_for.empty() || !scope.has(spec.name)) continue;
            if(scope.has(spec.alias_for)) throw std::invalid_argument("Argument supplied multiple times: "+spec.alias_for);
            const auto& value=scope.at(spec.name);
            try {
                if(spec.type=="integer") scope[spec.alias_for]=function_arg_value_type(get_value_<int>(value));
                else {
                    double real;
                    try { real=get_value_<double>(value); }
                    catch(const boost::bad_get&) { real=get_value_<int>(value); }
                    if(!std::isfinite(real)) throw std::invalid_argument("Expected finite real argument: "+spec.name);
                    scope[spec.alias_for]=function_arg_value_type(real);
                }
            } catch(const boost::bad_get&) { throw std::invalid_argument("Invalid value for argument: "+spec.name); }
            scope.erase(spec.name);
        }
    }
    symbol_value invoke(const scope_map& scope) const {
        const bool aliases=std::any_of(arguments_.begin(),arguments_.end(),[](const auto& spec){return !spec.alias_for.empty();});
        if(!aliases) return invoke_(scope,*this);
        auto normalized=scope;
        normalize_arguments(normalized);
        for(const auto& spec:arguments_) if(spec.required && !normalized.has(spec.name))
            throw std::invalid_argument("Missing required argument: "+spec.name);
        return invoke_(normalized,*this);
    }
};

void invoke_function_by_name(scope_map& context, const std::string& function_name);

namespace {
	json_logger::meta_data dump_info(chunked_voxel_storage* voxels) {
		if (voxels) {
			auto csize = voxels->chunk_size();
			auto left = voxels->grid_offset();
			auto nc = voxels->num_chunks();
			auto right = (left + nc.as<long>()) - (decltype(left)::element_type)1;
			auto sz = voxels->voxel_size();
			auto szl = (long)voxels->chunk_size();
			auto left_world = ((voxels->bounds()[0].as<long>() + left * szl).as<double>() * sz);
			auto right_world = ((voxels->bounds()[1].as<long>() + left * szl).as<double>() * sz);

			json_logger::meta_data md = {
				{"count", (long)voxels->count()},
				{"grid", left.format() + " - " + right.format()},
				{"bounds", voxels->bounds()[0].format() + " - " + voxels->bounds()[1].format()},
				{"world", left_world.format() + " - " + right_world.format()},
				{"bits", (long)voxels->value_bits()},
                {"type", std::string(voxels->value_type().name())},
				{"chunk_size", (long) csize}
			};

			if (voxels->has_value_type(voxel_uint32_t{})) {
				uint32_t v, mi = std::numeric_limits<uint32_t>::max(), ma = std::numeric_limits<uint32_t>::min();
				for (auto& ijk : *voxels) {
					voxels->Get(ijk, &v);
					if (v < mi) {
						mi = v;
					}
					if (v > ma) {
						ma = v;
					}
				}
				md.insert({ "min_value", (long)mi });
				md.insert({ "max_value", (long)ma });
			}

			return md;
		}
		return {};
	}
}

#ifdef WITH_IFC
template <typename Storage = chunked_voxel_storage>
class op_parse_ifc_file : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "string"} };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		using namespace std::filesystem;

		const std::string& pattern = scope.get_value<std::string>("input");
		boost::regex regex = ifcopenshell::geom::wildcard_filter::wildcard_string_to_regex(pattern);
		
		std::vector<ifcopenshell::file*> files;

		for (auto& entry : boost::make_iterator_range(recursive_directory_iterator("."), {})) {
			// strip off ./
			std::string filename = entry.path().string().substr(2);
			if (boost::regex_match(filename, regex)) {
				std::string filename = entry.path().string();
				{
					std::ifstream fs(filename.c_str());
					if (!fs.good()) {
						throw std::runtime_error("Unable to open file " + filename);
					}
				}
				ifcopenshell::file* f = new ifcopenshell::file(filename);
				if (!f->good()) {
					throw std::runtime_error("Unable to open file " + filename);
				}

				auto projects = f->instances_by_type("IfcProject");
				
				if (!projects.empty()) {
					// @nb: a copy has to be made, because instances_by_type() returns a reference
					//      from the live map of the file which is updated upon remove_entity()
					std::vector<express::base> projects_copy(projects.begin(), projects.end());
					if (projects.size() > 1) {
						for (auto it = projects_copy.begin() + 1; it != projects_copy.end(); ++it) {
							auto inverses = f->get_inverse(it->id(), nullptr, -1);
							f->remove_entity(*it);

							for (auto& inv : inverses) {
								if (inv.declaration().name() == "IFCRELAGGREGATES") {
									inv.set_attribute_value(4, projects_copy[0]);
								}
							}
						}
					}
				}

				files.push_back(f);
			}
		}
		
		if (files.empty()) {
			throw std::runtime_error("Not a single file matched pattern");
		}

		filtered_files_t ff;
		ff.files = files;

		return ff;
	}
};

#ifdef WITH_IFC
typedef ifcopenshell::geom::iterator iterator_t;
typedef std::vector<express::base> instance_list_t;
#endif

template <typename Storage = chunked_voxel_storage>
class op_create_geometry : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "ifcfile" }, { false, "include", "sequence"}, { false, "exclude", "sequence"}, { false, "optional", "integer"}, { false, "only_transparent", "integer"}, { false, "only_opaque", "integer"}, {false, "include_name", "string"}, {false, "exclude_name", "string"} };
		return nm_;
	}
		
	symbol_value invoke(const scope_map& scope) const {

		ifcopenshell::geom::entity_filter ef;
        // IFC names and script strings are UTF-8. Match wide characters so a
        // multibyte character is not treated as several independent regex atoms.
        std::wstring_convert<std::codecvt_utf8<wchar_t>> unicode;
        auto name_pattern = [&](const char* argument) -> boost::optional<std::wregex> {
            if (!scope.has(argument)) return boost::none;
            try {
                std::wregex pattern;
                pattern.imbue(std::locale(""));
                pattern.assign(unicode.from_bytes(scope.get_value<std::string>(argument)));
                return pattern;
            } catch (const std::regex_error& error) {
                throw std::invalid_argument(std::string("Invalid ") + argument + " regex: " + error.what());
            }
        };
        const auto include_name = name_pattern("include_name");
        const auto exclude_name = name_pattern("exclude_name");

		boost::optional<size_t> threads;
		if (scope.has("THREADS")) {
			int t = scope.get_value<int>("THREADS");
			if (t > 1) {
				threads = (size_t)t;
			}
		}

		bool only_transparent = scope.get_value_or<int>("only_transparent", 0) == 1;
		bool only_opaque = scope.get_value_or<int>("only_opaque", 0) == 1;

		// From IfcOpenShell v0.6.0 onwards, there is support for multiple
		// schemas at runtime so type identification is based on strings.
		std::string ifc_roof = "IfcRoof";
		std::string ifc_slab = "IfcSlab";
		std::string ifc_space = "IfcSpace";
		std::string ifc_opening = "IfcOpeningElement";
		std::string ifc_furnishing = "IfcFurnishingElement";
		auto& ef_elements = ef.entity_names;

		const filtered_files_t& ifc_files = scope.get_value<filtered_files_t>("input");

		ifcopenshell::geom::settings settings_surface;
		settings_surface.get<ifcopenshell::geom::settings::SiteLocalPlacement>().value = get_site_local_placement();
		settings_surface.get<ifcopenshell::geom::settings::BuildingLocalPlacement>().value = get_building_local_placement();
		settings_surface.get<ifcopenshell::geom::settings::SiteLocalTranslation>().value = get_site_local_translation();
		settings_surface.get<ifcopenshell::geom::settings::BuildingLocalTranslation>().value = get_building_local_translation();
		settings_surface.template get<ifcopenshell::geom::settings::UseElementHierarchy>().value = true;
		settings_surface.template get<ifcopenshell::geom::settings::IteratorOutput>().value = ifcopenshell::geom::settings::NATIVE;
		
		boost::optional<bool> include, roof_slabs;
		std::vector<std::string> entities;
		if (scope.has("include")) {
			entities = scope.get_value<std::vector<std::string> >("include");
			include = true;
		}
		if (scope.has("exclude")) {
			if (!entities.empty()) {
				throw std::runtime_error("include and exclude cannot be specified together");
			}
			entities = scope.get_value<std::vector<std::string> >("exclude");
			include = false;
		}

		if (include) {
			ef.include = *include;
			
			std::vector<std::string> entities_without_quotes;
			std::transform(entities.begin(), entities.end(), std::back_inserter(entities_without_quotes), [](const std::string& v) {
				// Interpreter tokens may retain quotes; direct typed command calls do not.
				if (v.size() >= 2 && ((v.front() == '"' && v.back() == '"') ||
				                      (v.front() == '\'' && v.back() == '\'')))
					return v.substr(1, v.size() - 2);
				return v;
			});

			ef_elements.insert(entities_without_quotes.begin(), entities_without_quotes.end());

			// Normally we want decompositions to be included, so that a wall with IfcBuildingElement parts is processed including it's parts. For spaces we do not want that.
			static const std::set<std::string> ONLY_SPACES{ { "IfcSpace" } };
			ef.traverse = ef_elements != ONLY_SPACES;

			if (*include) {
				if (ef_elements.find(ifc_roof) != ef_elements.end()) {
					// Including { IfcRoof, ... } then we need to include Slabs (as they are potentially roof slabs)
					ef_elements.insert(ifc_slab);
					roof_slabs = true;
				}
			} else {
				if (ef_elements.find(ifc_roof) == ef_elements.end()) {
					// Excluding NOT IfcRoof then we need to exclude Slabs as well (as they are potentially roof slabs)
					if (ef_elements.erase(ifc_slab) > 0) {
						roof_slabs = false;
					}
				}
			}
		} else {
			ef.include = false;
			ef.traverse = false;
			ef_elements = { ifc_space, ifc_opening, ifc_furnishing };
		}

		geometry_collection_t* geometries = new geometry_collection_t;

		auto filters_surface = std::vector<ifcopenshell::geom::filter_function>({ ef });

		bool at_least_one_succesful = false;

		for (auto ifc_file : ifc_files.files) {

			std::unique_ptr<iterator_t> iterator;

			iterator.reset(new iterator_t(std::make_unique<ifcopenshell::geom::open_cascade_kernel>(settings_surface), settings_surface, ifc_file, filters_surface, threads.get_value_or(1)));
			
			
			// For debugging geometry creation from IfcOpenShell
			// Logger::SetOutput(&std::cout, &std::cout);

			if (!iterator->initialize()) {
				continue;
			}

			at_least_one_succesful = true;

			int old_progress = -1;

			for (;;) {
				auto element = iterator->get();
                auto elem = dynamic_cast<elem_t*>(element.get());
                if (!elem) throw std::runtime_error("IfcOpenShell returned non-native geometry");
				bool process = true;
                if (include_name || exclude_name) {
                    const auto name = unicode.from_bytes(elem->name());
                    process = (!include_name || std::regex_search(name, *include_name)) &&
                              (!exclude_name || !std::regex_search(name, *exclude_name));
                }

				if (boost::to_lower_copy(elem->name()).find("nulpunt") != std::string::npos) {
					process = false;
				}

				auto elem_product = elem->product();
				if (elem->product().declaration().is("IfcBuildingElementPart")) {
					auto parents = elem->parents();
					if (parents.size()) {
						// Assume the first parent of a building element part is
						// the element that got it included by the hierarchical
						// processing of element filters.
						elem_product = parents.back()->product();
					}
				}
				if (roof_slabs && elem_product.declaration().is("IfcSlab")) {
					auto attr_value = elem_product.get("PredefinedType");
					std::string pdt = attr_value.type() == ifcopenshell::Argument_STRING ? (std::string)attr_value : std::string("");
					process = process && (pdt == "ROOF") == *roof_slabs;
				}

				if (ifc_files.filter) {
					try {
						process = process && ifc_files.filter(elem_product);
					} catch (...) {
						std::ostringstream oss;
						elem_product.to_string(oss);
						throw std::runtime_error("Error evaluating filter on " + oss.str());
					}
				}

				if (process) {
					auto comp = elem->geometry().as_compound();
					TopoDS_Compound compound = TopoDS::Compound(((ifcopenshell::geom::open_cascade_shape*)comp)->shape());
					delete comp;
					bool filtered_non_empty = true;
					if (only_transparent || only_opaque) {
						filtered_non_empty = false;
						TopoDS_Compound filtered;
						BRep_Builder B;
						B.MakeCompound(filtered);

						auto it = elem->geometry().begin();
						for (TopoDS_Iterator jt(compound); jt.More(); ++it, jt.Next()) {
							bool is_transparent = it->hasStyle() && it->style().has_transparency() && it->style().transparency > 1.e-9;
							if (only_transparent == is_transparent) {
								B.Add(filtered, jt.Value());
								filtered_non_empty = true;
							}
						}

						std::swap(compound, filtered);
					}

					if (filtered_non_empty) {
						const auto& m = elem->transformation().data()->ccomponents();
						gp_Trsf tr;
						tr.SetValues(
							m(0, 0), m(0, 1), m(0, 2), m(0, 3),
							m(1, 0), m(1, 1), m(1, 2), m(1, 3),
							m(2, 0), m(2, 1), m(2, 2), m(2, 3)
						);
						compound.Move(tr);
						BRepMesh_IncrementalMesh(compound, 0.001);
						geometries->push_back(std::make_pair(std::pair<void*, int>(ifc_file, elem->id()), compound));
					}
				}

				if (old_progress != iterator->progress()) {
					old_progress = iterator->progress();
					if (application_progress_callback) {
						(*application_progress_callback)(old_progress / 100.f);
					}
				}

				if (!iterator->next()) {
					break;
				}
			}

		}		

		if (scope.get_value_or<int>("optional", 0) == 0 && !at_least_one_succesful) {
			json_logger::message(json_logger::LOG_FATAL, "Failed to generate geometry");
			abort();
		}

		std::random_device rd;
		std::mt19937 g(rd());

		std::shuffle(geometries->begin(), geometries->end(), g);

		return geometries;
	}
};
#endif

#ifdef WITH_OCCT
namespace {
	chunked_voxel_storage* voxelize_2(chunked_voxel_storage* voxels, geometry_collection_t* surfaces) {
		progress_writer progress;
		processor p(voxels, progress);
		p.process(surfaces->begin(), surfaces->end(), SURFACE(), output(MERGED()));
		return voxels;
	}

	template <typename V = bit_t>
	chunked_voxel_storage* voxelize(geometry_collection_t* surfaces, double vsize, int chunksize, const boost::optional<int>& threads, bool use_volume, bool silent = false, const voxelizer_options& options = {}) {
		double x1, y1, z1, x2, y2, z2;
		int nx, ny, nz;

		Bnd_Box global_bounds;
		for (auto& p : *surfaces) {
			BRepBndLib::Add(p.second, global_bounds);
		}

		if (global_bounds.IsVoid()) {
			return new chunked_voxel_storage(make_vec<long>(0, 0, 0), vsize, chunksize, make_vec<size_t>(1U, 1U, 1U), V{});
		}

		global_bounds.Get(x1, y1, z1, x2, y2, z2);
		nx = (int)ceil((x2 - x1) / vsize);
		ny = (int)ceil((y2 - y1) / vsize);
		nz = (int)ceil((z2 - z1) / vsize);

		x1 -= vsize * get_padding();
		y1 -= vsize * get_padding();
		z1 -= vsize * get_padding();
		nx += get_padding() * 2;
		ny += get_padding() * 2;
		nz += get_padding() * 2;

		std::unique_ptr<fill_volume_t> method;
		if (use_volume) {
			method = std::make_unique<VOLUME>();
		} else {
			method = std::make_unique<SURFACE>();
		}

        if (options.execution_mode == voxelizer_execution_mode::two_pass) {
            // The executor schedules device parallelism. Keep host shape processing serial
            // so the surface collection shares one coarse allocation phase.
            auto storage = std::make_unique<chunked_voxel_storage>(x1, y1, z1, vsize, nx, ny, nz, chunksize, V{});
            progress_writer progress("voxelize", silent);
            processor p(storage.get(), progress);
            p.voxelization_options() = options;
            if (std::is_same<V, voxel_uint32_t>::value)
                p.process(surfaces->begin(), surfaces->end(), VOLUME_PRODUCT_ID(), output(MERGED()));
            else
                p.process(surfaces->begin(), surfaces->end(), *method, output(MERGED()));
            return storage.release();
        }
		if (std::is_same<V, voxel_uint32_t>::value) {
			
			// @todo, uint32 defaults to VOLUME_PRODUCT_ID, make this explicit
			// @why
			// pr.use_scanline() = false;

			chunked_voxel_storage* storage = new chunked_voxel_storage(x1, y1, z1, vsize, nx, ny, nz, chunksize, voxel_uint32_t{});

			if (threads && *threads != 1) {
				progress_writer progress("voxelize", silent);
				threaded_processor p(storage, *threads, progress);
				p.process(surfaces->begin(), surfaces->end(), VOLUME_PRODUCT_ID(), output(MERGED()));
				// @todo what actually happens to storage?
				delete storage;
				return p.voxels();
			} else {
				progress_writer progress("voxelize");
				processor pr(storage, progress);
				pr.process(surfaces->begin(), surfaces->end(), VOLUME_PRODUCT_ID(), output(MERGED()));
				return storage;
			}			

		} else {
			if (threads && *threads != 1) {
				progress_writer progress("voxelize", silent);
				threaded_processor p(x1, y1, z1, vsize, nx, ny, nz, chunksize, *threads, progress);
				p.process(surfaces->begin(), surfaces->end(), *method, output(MERGED()));
				return p.voxels();
			} else {
				progress_writer progress;
				auto voxels = factory().chunk_size(chunksize).create(x1, y1, z1, vsize, nx, ny, nz);
				// nb: the other constructor would tell the constructor to delete the created voxels
				processor p(voxels, progress);
				p.process(surfaces->begin(), surfaces->end(), *method, output(MERGED()));
				return voxels;
			}
		}
	}
}

template <typename Storage = chunked_voxel_storage>
class op_voxelize : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "surfaceset" }, {false, "VOXELSIZE", "real"}, {false, "type", "string"}, {false, "method", "string"}, {false, "execution_mode", "string"}, {false, "backend", "string"}, {false, "device", "integer"} };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		geometry_collection_t* surfaces = scope.get_value<geometry_collection_t*>("input");

		double vsize = scope.get_value<double>("VOXELSIZE");
		int cs = scope.get_value<int>("CHUNKSIZE");
		int t = scope.get_value<int>("THREADS");
		std::string ty = scope.get_value_or<std::string>("type", "bit");
		std::string method = scope.get_value_or<std::string>("method", "surface");
        const auto options = select_voxelizer(
            scope.get_value_or<std::string>("execution_mode", scope.get_value_or<std::string>("EXECUTION_MODE", "single_pass")),
            scope.get_value_or<std::string>("backend", scope.get_value_or<std::string>("VOXEL_BACKEND", "cpu")),
            scope.get_value_or<int>("device", scope.get_value_or<int>("VOXEL_DEVICE", 0)));
        if (options.execution_mode == voxelizer_execution_mode::two_pass) require_triangle_voxelizer(options.backend);

		if (method != "surface" && method != "volume") {
			throw std::runtime_error("Unsupported method " + method);
		}

		bool use_volume = method == "volume";

		if (surfaces->size() == 0) {
			// Just some arbitrary empty region
			if (ty == "bit") {
				return new Storage(make_vec<long>(0, 0, 0), vsize, cs, make_vec<size_t>(1U, 1U, 1U));
			} else {
				return new Storage(make_vec<long>(0, 0, 0), vsize, cs, make_vec<size_t>(1U, 1U, 1U), voxel_uint32_t{});
			}
		} else {
			if (ty == "bit") {
				return voxelize<bit_t>(surfaces, vsize, cs, t, use_volume, silent, options);
			} else {
				return voxelize<voxel_uint32_t>(surfaces, vsize, cs, t, use_volume, silent, options);
			}
		}
	}
};

#endif // WITH_OCCT

template <typename Storage = chunked_voxel_storage>
class op_voxelize_indexed : public voxel_operation {
public:
    const std::vector<argument_spec>& arg_names() const {
        static const std::vector<argument_spec> names{
            {true,"vertices","buffer"}, {true,"indices","buffer"},
            {false,"VOXELSIZE","real"}, {false,"CHUNKSIZE","integer"},
            {false,"type","string"}, {false,"method","string"},
            {false,"vertex_type","string"}, {false,"index_type","string"},
            {false,"backend","string"}, {false,"device","integer"}, {false,"epsilon","real"},
            {false,"execution_mode","string"}, {false,"padding","integer"}, {false,"grid","voxels"}, {false,"ranges","buffer"}};
        return names;
    }
    symbol_value invoke(const scope_map& scope) const {
        indexed_voxelization_options options;
        options.voxel_size=scope.get_value<double>("VOXELSIZE");
        const auto cs=scope.get_value<int>("CHUNKSIZE");
        if(cs <= 0) throw std::invalid_argument("Chunk size must be positive");
        options.chunk_size=size_t(cs);
        const int padding=scope.get_value_or<int>("padding",int(get_padding()));
        if(padding < 0) throw std::invalid_argument("Padding must be non-negative");
        options.padding=size_t(padding);
        if(scope.has("grid")) options.grid=scope.get_value<Storage*>("grid");
        if(scope.has("ranges")) options.ranges=scope.get_value<binary_buffer>("ranges");
        options.type=scope.get_value_or<std::string>("type","bit");
        options.method=scope.get_value_or<std::string>("method","surface");
        options.vertex_type=scope.get_value_or<std::string>("vertex_type","");
        options.index_type=scope.get_value_or<std::string>("index_type","");
        options.epsilon=scope.get_value_or<double>("epsilon",0.);
        options.execution=select_voxelizer(scope.get_value_or<std::string>("execution_mode","two_pass"),
            scope.get_value_or<std::string>("backend",scope.get_value_or<std::string>("VOXEL_BACKEND","cpu")),
            scope.get_value_or<int>("device",scope.get_value_or<int>("VOXEL_DEVICE",0)));
        return voxelize_indexed_geometry(scope.get_value<binary_buffer>("vertices"),
            scope.get_value<binary_buffer>("indices"),options).release();
    }
};

inline component_search component_search_from_scope(const scope_map& scope) {
    component_search search;
    if (scope.has("cube_size")) search.cube_size = scope.get_value<int>("cube_size");
    if (scope.has("manhattan_distance")) search.manhattan_distance = scope.get_value<int>("manhattan_distance");
    if (scope.has("euclidean_distance")) search.euclidean_distance = scope.get_value<double>("euclidean_distance");
    search.validate();
    return search;
}

inline std::vector<argument_spec> component_search_arguments(std::vector<argument_spec> names) {
    names.push_back({false, "cube_size", "integer"});
    names.push_back({false, "manhattan_distance", "integer"});
    names.push_back({false, "euclidean_distance", "real"});
    return names;
}

template <typename Storage = chunked_voxel_storage>
class op_label_components : public voxel_operation {
public:
    const std::vector<argument_spec>& arg_names() const {
        static const auto names = component_search_arguments({{true, "input", "voxels"}});
        return names;
    }
    symbol_value invoke(const scope_map& scope) const {
        return label_components(scope.get_value<Storage*>("input"), component_search_from_scope(scope));
    }
};

template <typename Storage = chunked_voxel_storage>
class op_print_components : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = component_search_arguments({ { true, "input", "voxels" } });
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* voxels = scope.get_value<Storage*>("input");
		connected_components(voxels, [](Storage* c) {
			std::cout << "Component " << c->count() << std::endl;
		}, component_search_from_scope(scope));
		symbol_value v;
		return v;
	}
};


template <typename Storage = chunked_voxel_storage>
class op_count_components : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = component_search_arguments({ { true, "input", "voxels" } });
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* voxels = scope.get_value<Storage*>("input");
		int cnt = 0;
		connected_components(voxels, [&cnt](Storage* c) {
			++cnt;
		}, component_search_from_scope(scope));
		symbol_value v = cnt;
		return v;
	}
};

template <typename Storage = chunked_voxel_storage>
class op_print_values : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" } };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		auto voxels = scope.get_value<Storage*>("input");
		uint32_t v;
		std::set<uint32_t> vs;
		for (auto& ijk : *voxels) {
			voxels->Get(ijk, &v);
			vs.insert(v);
		}
		bool first = true;
		for (auto& x : vs) {
			if (!first) {
				std::cout << " ";
			}
			first = false;
			std::cout << x;
		}
		symbol_value vv;
		return vv;
	}
};

template <typename Storage = chunked_voxel_storage>
class op_describe_components : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = component_search_arguments({ { true, "output_path", "string" }, { true, "input", "voxels" } });
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		const std::string output_path = scope.get_value<std::string>("output_path");
		std::ofstream ofs(output_path.c_str());
		ofs << "[";
		bool first = true;
		Storage* voxels = scope.get_value<Storage*>("input");
		connected_components(voxels, [&ofs, &first](Storage* c) {
			if (!first) {
				ofs << ",";
			}
			auto info = dump_info(c);
			ofs << json_logger::to_json_string(info);
			first = false;
		}, component_search_from_scope(scope));
		ofs << "]";
		symbol_value v;
		return v;
	}
};

#ifdef OLD_GROUP_BY
#include <boost/asio/thread_pool.hpp>
#include <boost/asio/post.hpp>
#endif
#include <thread>
#include <mutex>

namespace {
	template <typename T>
	class mt_list : public std::list<T> {
		std::mutex m;
	public:
		void push_back(const T& t) {
			std::lock_guard<std::mutex> lock{ m };
			std::list<T>::push_back(t);
		}
	};

#ifdef OLD_GROUP_BY
	template <typename Fn>
	void group_by(chunked_voxel_storage* groups, chunked_voxel_storage* voxels, Fn fn, int threads=1) {

		uint32_t v;
		std::set<uint32_t> vs;
		for (auto& ijk : *groups) {
			groups->Get(ijk, &v);
			vs.insert(v);
		}

		bit_t desc_bits;

		mt_list<std::pair<uint32_t, chunked_voxel_storage*>> results;
		boost::asio::thread_pool pool(threads); // 4 threads
		
		auto process = [&fn, &groups, &desc_bits, &voxels, &results, &threads](uint32_t id) {
			uint32_t vv;
			// A {0,1} dataset of `groups`==`id`
			auto where_id = groups->empty_copy_as(&desc_bits);
			for (auto& ijk : *groups) {
				groups->Get(ijk, &vv);
				if (vv == id) {
					where_id->Set(ijk);
				}
			}

			auto c = voxels->boolean_intersection(where_id);

			delete where_id;

			if (threads <= 1) {
				fn(id, c);
			} else {
				results.push_back({ id, c });
			}
		};

		for (auto& id : vs) {
			if (threads > 1) {
				boost::asio::post(pool, std::bind(process, id));
			} else {
				process(id);
			}
		}

		if (threads > 1) {
			
			pool.join();
			for (auto& r : results) {
				fn(r.first, r.second);
			}
		}
	}
#else
	template <typename Fn>
	void group_by(chunked_voxel_storage* groups, chunked_voxel_storage* voxels, Fn fn, std::map<uint32_t, size_t>& counts, bool use_bits=true, bool conserve_memory=true, bool only_counts=false) {

		uint32_t v;
		
		// conserve_memory=false
		std::map<uint32_t, chunked_voxel_storage*> map;
		
		// conserve_memory=true
		uint32_t target;
		std::set<uint32_t> vs;
		std::set<uint32_t>::const_iterator vs_it;
		chunked_voxel_storage* single;

		{
			auto acvs_voxels = voxels;
			auto acvs_groups = groups;

			if (!acvs_voxels || !acvs_groups) {
				throw std::runtime_error("Group operations are not supported on non-chunked storage");
			}

			if (!(acvs_voxels->grid_offset() == acvs_groups->grid_offset()).all()) {
				throw std::runtime_error("Group operations on unaligned voxel grids are not supported");
			}
		}

		if (conserve_memory) {
			for (auto& ijk : *voxels) {
				groups->Get(ijk, &v);
				vs.insert(v);
			}
			vs_it = vs.begin();
		} 
		
	repeat:

		if (conserve_memory) {
			if (vs_it == vs.end()) {
				return;
			}

			target = *vs_it;

			if (use_bits) {
				static bit_t fmt;
				single = voxels->empty_copy_as(&fmt);
			} else {
				single = voxels->empty_copy();
			}
		}

		// @todo use regions for multi threading
		for (auto& ijk : *voxels) {
			groups->Get(ijk, &v);

			if (conserve_memory) {
				if (v != target) {
					continue;
				}
			} else {
				if (v == 0) {
					continue;
				}
			}

			if (only_counts) {
				counts[v] ++;
				continue;
			}

			chunked_voxel_storage* r;

			if (conserve_memory) {
				r = single;
			} else {
				auto it = map.find(v);
				if (it == map.end()) {
					if (use_bits) {
						static bit_t fmt;
						map.insert({ v, r = voxels->empty_copy_as(&fmt) });
					} else {
						map.insert({ v, r = voxels->empty_copy() });
					}
				} else {
					r = it->second;
				}
			}

			if (use_bits) {
				r->Set(ijk);
			} else {
				voxels->Get(ijk, &v);
				r->Set(ijk, &v);
			}
		}

		if (conserve_memory) {
			fn(target, single);
			delete single;
			vs_it++;
			goto repeat;
		}

		for (auto& r : map) {
			fn(r.first, r.second);

			// @todo double check, untested
			delete r.second;
		}
	}
#endif
}

template <typename Storage = chunked_voxel_storage>
class op_describe_group_by : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "output_path", "string" }, { true, "input", "voxels" }, { true, "groups", "voxels" }, { false, "use_bits", "integer" }, { false, "conserve_memory", "integer" }, { false, "only_counts", "integer" } };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		const std::string output_path = scope.get_value<std::string>("output_path");
		std::ofstream ofs(output_path.c_str());
		ofs << "[";
		bool first = true;
		Storage* voxels = scope.get_value<Storage*>("input");
		
		auto groups = scope.get_value<Storage*>("groups");

		if (!groups->has_value_type(voxel_uint32_t{})) {
			throw std::runtime_error("Expected a uint stored dataset for groups");
		}

		bool use_bits = scope.get_value_or<int>("use_bits", 1) == 1;
		bool conserve_memory = scope.get_value_or<int>("conserve_memory", 0) == 1;
		bool only_counts = scope.get_value_or<int>("only_counts", 0) == 1;

		std::map<uint32_t, size_t> counts;

		group_by(groups, voxels, [&ofs, &first](uint32_t id, Storage* c) {
			if (!first) {
				ofs << ",";
			}
			auto info = dump_info(c);
			info["id"] = static_cast<long>(id);
			ofs << json_logger::to_json_string(info);
			first = false;
			// @nb `c` is deleted automatically after this function body exits
			// @todo use unique_ptr&&
		}
#ifdef OLD_GROUP_BY
		,scope.get_value_or<int>("THREADS", 1)
#else
		, counts
		, use_bits
		, conserve_memory
		, only_counts
#endif
		);

		if (only_counts) {
			for (auto& p : counts) {
				if (!first) {
					ofs << ",";
				}
				json_logger::meta_data info = {
					{"id", (long)p.first},
					{"count", (long)p.second}
				};
				ofs << json_logger::to_json_string(info);
				first = false;
			}
		}

		ofs << "]";

		symbol_value v_null;
		return v_null;
	}
};

template <typename Storage = chunked_voxel_storage>
class op_keep_components : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = component_search_arguments({ { true, "input", "voxels" }, { true, "min_size", "integer" } });
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* voxels = scope.get_value<Storage*>("input");
		auto result = voxels->empty_copy();
		size_t min_size = (size_t) scope.get_value<int>("min_size");

		connected_components(voxels, [&result, &min_size](Storage* c) {
			if (c->count() >= min_size) {
				result->boolean_union_inplace(c);
			}
		}, component_search_from_scope(scope));

		return result;
	}
};

#ifdef WITH_OCCT
namespace {
	template <typename Fn, typename Fn2>
	void revoxelize_and_check_overlap(chunked_voxel_storage* voxels, const geometry_collection_t& surfaces, bool indiv_face, int factor, Fn fn, Fn2 fn2) {
		BRep_Builder B;

		TopoDS_Compound face_subset_all_elem;
		B.MakeCompound(face_subset_all_elem);

		for (auto& pair : surfaces) {
			TopoDS_Compound face_subset;
			B.MakeCompound(face_subset);

			bool any = false;

			int face_idx = 0;

			std::list<TopoDS_Compound> items;

			if (indiv_face) {
				TopExp_Explorer exp(pair.second, TopAbs_FACE);
				for (; exp.More(); exp.Next(), ++face_idx) {
					TopoDS_Compound C;
					B.MakeCompound(C);
					B.Add(C, exp.Current());
					items.emplace_back(C);
				}
			} else {
				items.push_back(pair.second);
			}

			for (auto& item : items) {
				geometry_collection_t single = { { pair.first, item} };

				auto vs = voxels->empty_copy();
				voxelize_2(vs, &single);
				auto x = vs->boolean_intersection(voxels);

				json_logger::message(
					json_logger::LOG_DEBUG,
					std::string("#") + std::to_string(pair.first.second) + ": " + std::to_string(x->count()) + "/" + std::to_string(vs->count())
				);

				// std::cout << "#" << pair.first << std::endl;
				// std::cout << "vs ";
				// dump_info(vs);
				// std::cout << "x  ";
				// dump_info(x);

				if (vs->count() > 0 && x->count() * factor >= vs->count()) {
					// @todo I thought that a valid non-null face would result in at least once voxel.
					//       there might be differences here with scanline filling and box intersection.
					if (indiv_face) {
						auto face = TopoDS_Iterator(item).Value();
						B.Add(face_subset, face);
						B.Add(face_subset_all_elem, face);
					}
					any = true;
				}

				delete vs;
				delete x;

				face_idx++;
			}

			if (any) {
				fn(pair.first, face_subset);
			}
		}

		fn2(face_subset_all_elem);
	}

}

#endif // WITH_OCCT

namespace {
	class json_visitor {
	public:
		typedef std::string result_type;

		std::string operator()(const boost::blank&) const {
			return "null";
		}

		std::string operator()(int v) const {
			return boost::lexical_cast<std::string>(v);
		}

		std::string operator()(double v) const {
			return boost::lexical_cast<std::string>(v);
		}

		std::string operator()(const std::string& v) const {
			// assume properly escaped.
			return "\"" + v + "\"";
		}

		std::string operator()(const function_arg_value_type& v) const {
			return v.apply_visitor(*this);
		}

		std::string operator()(filtered_files_t const v) const {
#ifdef WITH_IFC
			return "{\"num_files\":" + boost::lexical_cast<std::string>(v.files.size()) + "}";
#else
			return "{}";
#endif
		}

		std::string operator()(geometry_collection_t* const v) const {
			#ifdef WITH_OCCT
            return "{\"num_geometries\":" + boost::lexical_cast<std::string>(v->size()) + "}";
#else
            return "null";
#endif
		}

		std::string operator()(chunked_voxel_storage* const v) const {
			return "{\"count\":" + boost::lexical_cast<std::string>(v->count()) + "}";
		}
		std::string operator()(const binary_buffer& v) const {
			return "{\"buffer_bytes\":" + std::to_string(v.second ? v.second->size() : 0) + "}";
		}
	};
}

template <typename Storage = chunked_voxel_storage>
class op_json_stats : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "output_path", "string" }, { false, "variables", "sequence"} };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {		
		const std::string output_path = scope.get_value<std::string>("output_path");
		std::vector<std::string> vars;
		if (scope.has("variables")) {
			vars = scope.get_value<std::vector<std::string> >("variables");
		} else {
			for (auto& p : scope) {
				vars.push_back(p.first);
			}
		}

		std::ofstream json(output_path.c_str());
		json << "{";

		int n = 0;

		for (auto& k : vars) {
			auto it = scope.find(k);
			if (it != scope.end()) {
				if (n) {
					json << ",";
				}
				json_visitor v;
				json << "\"" << k << "\":" << it->second.apply_visitor(v);
				++n;
			}			
		}

		json << "}";

		symbol_value v;
		return v;
	}
};


#ifdef WITH_IFC

template <typename Storage = chunked_voxel_storage>
class op_export_elements : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "ifcfile" }, { true, "input_voxels", "voxels" }, { true, "input_surfaces", "surfaceset" }, { true, "output_path", "string" }, {false, "individual_faces", "integer"}, {false, "factor", "integer"}, {false, "face_count", "integer"} };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		const filtered_files_t& ifc_files = scope.get_value<filtered_files_t>("input");
		Storage* voxels = scope.get_value<Storage*>("input_voxels");
		geometry_collection_t* surfaces = scope.get_value<geometry_collection_t*>("input_surfaces");
		const std::string output_path = scope.get_value<std::string>("output_path");
		const bool individual_faces = scope.get_value_or<int>("individual_faces", 1) == 1;
		const int factor = scope.get_value_or<int>("factor", 2);
		const int face_count = scope.get_value_or<int>("face_count", 3);

		std::ofstream json(output_path.c_str());
		json << "[\n";
		int n = 0;

		revoxelize_and_check_overlap(voxels, *surfaces, individual_faces, factor, [&json, &n, &individual_faces, &face_count](std::pair<void*, int> iden, const TopoDS_Compound& face_subset) {
			bool include = !individual_faces;
			if (individual_faces) {
				TopExp_Explorer exp(face_subset, TopAbs_FACE);
				int num_faces = 0;
				for (; exp.More(); exp.Next()) {
					num_faces++;
				}

				// @todo arbitrary value alert
				if (num_faces > face_count) {
					include = true;
				}
			}
			if (include) {
				std::string guid = (std::string)((ifcopenshell::file*)iden.first)->instance_by_id(iden.second).template as<express::entity>().get("GlobalId");
				if (n++) {
					json << ",\n";
				}
				json << "{\"id\":" << iden.second << ",\"guid\":\"" << guid << "\"}";
			}
		}, [&output_path](const TopoDS_Compound& face_subset_all_elem) {
		});

		json << "\n]";

		symbol_value v;
		return v;
	}
};

template <typename Storage = chunked_voxel_storage>
class op_export_ifc : public voxel_operation  {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "ifcfile" }, { true, "input_voxels", "voxels" }, { true, "input_surfaces", "surfaceset" }, { true, "output_path", "string" } };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		const filtered_files_t& ifc_files = scope.get_value<filtered_files_t>("input");
		if (ifc_files.files.size() != 1) {
			throw std::runtime_error("Only single file inputs supported for this operation");
		}
		auto f0 = ifc_files.files[0];
		ifcopenshell::file new_file(f0->schema());
		auto ps = f0->instances_by_type("IfcProject");
		for (auto& p : ps) {
			new_file.add_entity(p);
		}
		
		Storage* voxels = scope.get_value<Storage*>("input_voxels");
		geometry_collection_t* surfaces = scope.get_value<geometry_collection_t*>("input_surfaces");
		const std::string output_path = scope.get_value<std::string>("output_path");

		revoxelize_and_check_overlap(voxels, *surfaces, true, 2, [&f0, &new_file](std::pair<void*, int> iden, const TopoDS_Compound& face_subset) {
			TopExp_Explorer exp(face_subset, TopAbs_FACE);
			int num_faces = 0;
			for (; exp.More(); exp.Next()) {
				num_faces++;
			}

			// @todo arbitrary value alert
			if (num_faces >= 1) {
				auto inst = f0->instance_by_id(iden.second);
				new_file.add_entity(inst);
				auto refs = f0->traverse(inst);
				for (auto& r : refs) {
					if (r.declaration().is("IfcRepresentationItem")) {
						auto styles = r.template as<express::entity>().get_inverse("StyledByItem");
						for (auto& s : styles) {
							new_file.add_entity(s);
						}
					}
				}
				auto asses = inst.template as<express::entity>().get_inverse("HasAssociations");
				for (auto& rel : asses) {
					auto relrefs = f0->traverse(rel);
					for (auto& r : relrefs) {
						if (r.declaration().is("IfcMaterial")) {
							new_file.add_entity(rel);
							auto styles = r.template as<express::entity>().get_inverse("HasRepresentation");
							for (auto& s : styles) {
								new_file.add_entity(s);
							}
						}
					}
				}
				auto ops = inst.template as<express::entity>().get_inverse("HasOpenings");
				for (auto& rel : ops) {
					new_file.add_entity(rel);
				}
			}
		}, [&output_path](const TopoDS_Compound& face_subset_all_elem) {
		});

		{
			std::ofstream fs(output_path.c_str());
			fs << new_file;
		}

		symbol_value v;
		return v;
	}
};

#endif

#ifdef WITH_OCCT
template <typename Storage = chunked_voxel_storage>
class op_dump_surfaces : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input_voxels", "voxels" }, { true, "input_surfaces", "surfaceset" }, { true, "output_path", "string" } };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* voxels = scope.get_value<Storage*>("input_voxels");
		geometry_collection_t* surfaces = scope.get_value<geometry_collection_t*>("input_surfaces");
		const std::string output_path = scope.get_value<std::string>("output_path");

		revoxelize_and_check_overlap(voxels, *surfaces, true, 2, [&output_path](std::pair<void*, int> iden, const TopoDS_Compound& face_subset) {
			std::string fn = output_path + DIRSEP + std::to_string(iden.second) + ".brep";
			std::ofstream fs(fn.c_str());
			BRepTools::Write(face_subset, fs);
		}, [&output_path](const TopoDS_Compound& face_subset_all_elem) {
			std::string fn = output_path + DIRSEP + "all.brep";
			std::ofstream fs(fn.c_str());
			BRepTools::Write(face_subset_all_elem, fs);
		});		

		symbol_value v;
		return v;
	}
};
#endif // WITH_OCCT

template <typename Storage = chunked_voxel_storage>
class op_fill_gaps : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" } };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* voxels = scope.get_value<Storage*>("input");
		threaded_post_process<fill_gaps> tpp(scope.get_value<int>("THREADS"));
		tpp.set_progress_callback(application_progress_callback);
		tpp.silent = silent;
		return tpp(voxels);
	}
};

template <typename Storage = chunked_voxel_storage>
class op_offset : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" } };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* voxels = scope.get_value<Storage*>("input");
		threaded_post_process< offset<> > tpp(scope.get_value<int>("THREADS"));
		tpp.set_progress_callback(application_progress_callback);
		tpp.silent = silent;
		return tpp(voxels);
	}
};

template <typename Storage = chunked_voxel_storage>
class op_zeros : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" } };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* voxels = scope.get_value<Storage*>("input");
		// @todo also implement empty_copy_as() here.
		return voxels->empty_copy();
	}
};

#ifdef WITH_OCCT
template <int plane_or_halfspace=0, typename Storage = chunked_voxel_storage>
class op_plane : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" }, {true, "a", "real"}, {true, "b", "real"}, {true, "c", "real"}, {true, "d", "real"} };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* v = scope.get_value<Storage*>("input");
		
		auto voxels = v;
		if (voxels == nullptr) {
			throw std::runtime_error("expected chunked storage");
		}

		auto result = voxels->empty_copy();

		if (voxels->count() == 0) {
			return result;
		}
		
		gp_Pln pln(
			scope.get_value<double>("a"),
			scope.get_value<double>("b"),
			scope.get_value<double>("c"),
			scope.get_value<double>("d")
		);
		
		auto left = voxels->grid_offset();
		auto sz = voxels->voxel_size();
		auto szl = (long)voxels->chunk_size();
		auto left_world = ((voxels->bounds()[0].template as<long>() + left * szl).template as<double>() * sz);
		auto right_world = ((voxels->bounds()[1].template as<long>() + left * szl).template as<double>() * sz);

		BRepPrimAPI_MakeBox mb(gp_Pnt(
			left_world.template get<0>(),
			left_world.template get<1>(),
			left_world.template get<2>()
		), gp_Pnt(
			right_world.template get<0>(),
			right_world.template get<1>(),
			right_world.template get<2>()
		));

		auto box = mb.Solid();
		static double inf = std::numeric_limits<double>::infinity();
		std::array<std::array<double, 2>, 2> uv_min_max = {{ {{+inf, +inf}}, {{-inf,-inf}} }};

		TopExp_Explorer exp(box, TopAbs_VERTEX);
		for (; exp.More(); exp.Next()) {
			auto p = BRep_Tool::Pnt(TopoDS::Vertex(exp.Current()));
			auto p2d = ProjLib::Project(pln, p);
			for (int i = 0; i < 2; ++i) {
				auto v = p2d.ChangeCoord().ChangeCoord(i + 1);
				auto& min_v = uv_min_max[0][i];
				auto& max_v = uv_min_max[1][i];
				if (v < min_v) min_v = v;
				if (v > max_v) max_v = v;
			}
		}

		auto face = BRepBuilderAPI_MakeFace(pln,
			uv_min_max[0][0], uv_min_max[1][0],
			uv_min_max[0][1], uv_min_max[1][1]
		).Face();

		TopoDS_Shape bool_result;

		if (plane_or_halfspace == 0) {
			bool_result = BRepAlgoAPI_Common(face, box).Shape();
		} else {
			BRepGProp_Face prop(face);
			double u1, u2, v1, v2;
			prop.Bounds(u1, u2, v1, v2);
			gp_Pnt p;
			gp_Vec v;
			prop.Normal((u1 + u2) / 2., (v1 + v2) / 2, p, v);
			// mass opposite of normal
			BRepPrimAPI_MakeHalfSpace mhs(face, p.XYZ() - v.XYZ());
			bool_result = BRepAlgoAPI_Common(box, mhs.Solid()).Shape();
		}

		TopoDS_Compound C;
		if (bool_result.ShapeType() == TopAbs_COMPOUND) {
			C = TopoDS::Compound(bool_result);
		} else {
			BRep_Builder B;
			B.MakeCompound(C);
			B.Add(C, bool_result);
		}

		BRepMesh_IncrementalMesh(C, 0.001);
		
		geometry_collection_t* single = new geometry_collection_t{ { {nullptr, 0}, C} };
		return single;
	}
};

#else
// Grid-native plane and halfspace masks for builds without OCCT.
// Halfspace voxel centers satisfy a*x + b*y + c*z + d <= 0.
// Plane voxels have half-open cells intersecting a*x + b*y + c*z + d = 0.
template <int plane_or_halfspace=0, typename Storage = chunked_voxel_storage>
class op_plane : public voxel_operation {
public:
    const std::vector<argument_spec>& arg_names() const {
        static const std::vector<argument_spec> names{{true,"input","voxels"},
            {true,"a","real"},{true,"b","real"},{true,"c","real"},{true,"d","real"}};
        return names;
    }
    symbol_value invoke(const scope_map& scope) const {
        auto input = scope.get_value<Storage*>("input");
        if(!input) throw std::invalid_argument("expected chunked storage");
        const std::array<double,3> normal{scope.get_value<double>("a"),
            scope.get_value<double>("b"),scope.get_value<double>("c")};
        const double d = scope.get_value<double>("d");
        if (!std::isfinite(d) || !std::isfinite(normal[0]) || !std::isfinite(normal[1]) ||
            !std::isfinite(normal[2]) || (normal[0]==0 && normal[1]==0 && normal[2]==0))
            throw std::invalid_argument("Plane requires finite coefficients and a nonzero normal");
        const bit_t format{};
        std::unique_ptr<Storage> result(input->empty_copy_as(&format));
        const auto cs = input->chunk_size();
        const auto origin = input->grid_offset().template as<double>() * double(cs);
        const auto chunks = input->num_chunks();
        const double plane_d=d/input->voxel_size();
        if(!std::isfinite(plane_d)) throw std::invalid_argument("Non-finite plane in voxel coordinates");
        const bool lower_open=normal[0]<0 || normal[1]<0 || normal[2]<0;
        const bool upper_open=normal[0]>0 || normal[1]>0 || normal[2]>0;
        const double radius=plane_or_halfspace==0 ? .5*
            (std::abs(normal[0])+std::abs(normal[1])+std::abs(normal[2])) : 0.;
        auto above=[&](double value) { return plane_or_halfspace==0 && lower_open ? value<radius : value<=radius; };
        auto below=[&](double value) { return plane_or_halfspace!=0 || (upper_open ? value> -radius : value>= -radius); };
        for (size_t z=0;z<chunks.template get<2>();++z)
        for (size_t y=0;y<chunks.template get<1>();++y)
        for (size_t x=0;x<chunks.template get<0>();++x) {
            const auto chunk = make_vec<size_t>(x,y,z);
            const auto lower = chunk * cs;
            double minimum=plane_d, maximum=plane_d;
            for (size_t axis=0;axis<3;++axis) {
                const double lo=origin.get(axis)+double(lower.get(axis))+.5;
                const double hi=lo+double(cs-1);
                minimum+=std::min(normal[axis]*lo,normal[axis]*hi);
                maximum+=std::max(normal[axis]*lo,normal[axis]*hi);
            }
            if (!above(minimum) || !below(maximum)) continue;
            if (above(maximum) && below(minimum)) {
                result->create_constant(chunk,1); continue;
            }
            for (size_t k=0;k<cs;++k) for (size_t j=0;j<cs;++j) for (size_t i=0;i<cs;++i) {
                const auto point=lower+make_vec<size_t>(i,j,k);
                double value=plane_d;
                for (size_t axis=0;axis<3;++axis)
                    value+=normal[axis]*(origin.get(axis)+double(point.get(axis))+.5);
                if (above(value) && below(value)) result->Set(point);
            }
        }
        return result.release();
    }
};

#endif // WITH_OCCT

template <typename Storage = chunked_voxel_storage>
class op_offset_xy : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" }, { true, "d", "length" } };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		int d = scope.get_length("d");
		Storage* voxels = scope.get_value<Storage*>("input");

#if 0
		auto current = voxels;
		while (d) {
			auto ofs = threaded_post_process< offset<1, 2> >(scope.get_value<int>("THREADS"))(current);
			if (current != voxels) {
				// don't delete the voxels in program scope
				delete current;
			}
			current = ofs;
			d--;
		}
#else
		auto current = voxels->copy();
		while (d) {
			threaded_post_process< offset<1, 2> > tpp(scope.get_value<int>("THREADS"));
			// @todo progress not propagated as it's within a loop
			tpp.silent = silent;
			auto ofs = tpp(current);
			auto next = current->boolean_union(ofs);
			delete ofs;
			delete current;
			current = next;
			d--;
		}
#endif

		return current;
	}
};


template <typename Storage = chunked_voxel_storage>
class op_outmost : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" } };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* voxels = scope.get_value<Storage*>("input");
		threaded_post_process<keep_outmost> tpp(1);
		tpp.set_progress_callback(application_progress_callback);
		tpp.silent = silent;
		return tpp(voxels);
	}
};

template <typename Storage = chunked_voxel_storage>
class op_count : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" } };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* voxels = scope.get_value<Storage*>("input");
		function_arg_value_type var = (int) voxels->count();
		return var;
	}
};


class op_estimate_surface_area : public voxel_operation {
public:
    const std::vector<argument_spec>& arg_names() const {
        static const std::vector<argument_spec> names{{true,"input","voxels"}};
        return names;
    }

    symbol_value invoke(const scope_map& scope) const {
        auto* input=scope.get_value<chunked_voxel_storage*>("input");
        if(!input || !input->has_value_type(normal_and_curvature_t{}))
            throw std::invalid_argument("estimate_surface_area requires a normal/curvature grid");
		// Kahan summation algorithm
        double sum=0., compensation=0.;
        for(const auto& position:*input) {
            normal_and_curvature_t::storage_type packed;
            input->Get(position,&packed);
            const double x=packed.nxyz_curv[0], y=packed.nxyz_curv[1], z=packed.nxyz_curv[2];
            const double l1=std::abs(x)+std::abs(y)+std::abs(z);
            if(l1==0.)
                throw std::invalid_argument("estimate_surface_area requires a nonzero normal at every occupied voxel");
            // Normalize before inverting ||n||_1. The packing scale cancels;
            // curvature and the sign of the normal do not affect the area.
            const double weight=std::sqrt(x*x+y*y+z*z)/l1;
            const double adjusted=weight-compensation;
            const double next=sum+adjusted;
            compensation=(next-sum)-adjusted;
            sum=next;
        }
        const double h=input->voxel_size();
        return function_arg_value_type(sum*h*h);
    }
};

template <typename Storage = chunked_voxel_storage>
class op_free: public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" } };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* voxels = scope.get_value<Storage*>("input");
		delete voxels;
		symbol_value v;
		return v;
	}
};

template <typename Storage = chunked_voxel_storage>
class op_assert : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels|integer" } };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		try {
			auto voxels = scope.get_value<Storage*>("input");
			if (voxels->count() == 0) {
				throw assertion_error("Failed assert");
			}
		} catch (scope_map::value_error&) {
			auto v = scope.get_value<int>("input");
			if (v == 0) {
				throw assertion_error("Failed assert");
			}
		}
		symbol_value v;
		return v;
	}
};

template <typename Storage = chunked_voxel_storage>
class op_volume : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" } };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* voxels = scope.get_value<Storage*>("input");
		threaded_post_process<traversal_voxel_filler_separate_components> tpp(1);
		tpp.set_progress_callback(application_progress_callback);
		tpp.silent = silent;
		return tpp(voxels);
	}
};

template <typename Storage = chunked_voxel_storage>
class op_volume_2 : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" } };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* voxels = scope.get_value<Storage*>("input");
		if (voxels->count() == 0) {
			return voxels->empty_copy();
		}
		threaded_post_process<traversal_voxel_filler_inverse> tpp(1);
		tpp.set_progress_callback(application_progress_callback);
		tpp.silent = silent;
		return (voxels);
	}
};

template <typename Storage = chunked_voxel_storage>
class op_volume_inverted : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" },
            {false,"test_bounds","integer"},{false,"seed","string"} };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* voxels = scope.get_value<Storage*>("input");
        traversal_voxel_filler filler;
        filler.start_outside=true;
        filler.invert=false;
        filler.test_bounds=scope.get_value_or<int>("test_bounds",1)!=0;
        if(scope.has("seed")) {
            const auto corner=scope.get_value<std::string>("seed");
            if(corner.size()!=14 || corner[4]!='_' || corner[9]!='_')
                throw std::invalid_argument("exterior seed must specify minx/maxx_miny/maxy_minz/maxz");
            auto position=make_vec<size_t>(0,0,0);
            for(size_t a=0;a<3;++a) {
                const auto part=corner.substr(a*5,4);
                const std::string axis(1,"xyz"[a]);
                if(part=="max"+axis) position.get(a)=voxels->extents().get(a)-1;
                else if(part!="min"+axis)
                    throw std::invalid_argument("exterior seed must specify minx/maxx_miny/maxy_minz/maxz");
            }
            filler.seed=position;
        }
        filler.set_progress_callback(application_progress_callback);
        filler.silent=silent;
        try { return filler(voxels); }
        catch(...) { delete filler.output; throw; }
	}
};

template <typename Storage = chunked_voxel_storage>
class op_invert : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" } };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* voxels = scope.get_value<Storage*>("input");
		return voxels->inverted();
	}
};

template <typename Storage = chunked_voxel_storage>
class op_fill_volume : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" } };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* voxels = scope.get_value<Storage*>("input");
		Storage* volume = threaded_post_process<traversal_voxel_filler_separate_components>(1)(voxels);
		Storage* combined = volume->boolean_union(voxels);
		delete volume;
		return combined;
	}
};

template <auto Fn, typename Storage = chunked_voxel_storage>
class op_boolean : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "a", "voxels" }, { true, "b", "voxels" }, {false, "if_non_empty", "integer"} };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* a = scope.get_value<Storage*>("a");
		Storage* b = scope.get_value<Storage*>("b");
		if (scope.get_value_or<int>("if_non_empty", 0) == 1 && b->count() == 0) {
			return a;
		}
		return (a->*Fn)(b);
	}
};

#include "resample.h"

template <typename Storage = chunked_voxel_storage>
class op_resample : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" }, { true, "factor", "integer"} };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* voxels = scope.get_value<Storage*>("input");
		int value = scope.get_value<int>("factor");
		return resampler(value)(voxels);
	}
};

template <typename Storage = chunked_voxel_storage>
class op_union : public op_boolean<&Storage::boolean_union, Storage> {};
template <typename Storage = chunked_voxel_storage>
class op_subtract : public op_boolean<&Storage::boolean_subtraction, Storage> {};
template <typename Storage = chunked_voxel_storage>
class op_intersect : public op_boolean<&Storage::boolean_intersection, Storage> {};

#include "shift.h"
#include "sweep.h"
#include "collapse.h"

class op_project : public voxel_operation {
public:
    const std::vector<argument_spec>& arg_names() const {
        static const std::vector<argument_spec> names{{true,"input","voxels"},
            {true,"axis","string"},{true,"direction","integer"}};
        return names;
    }
    symbol_value invoke(const scope_map& scope) const {
        auto* input=scope.get_value<chunked_voxel_storage*>("input");
        const auto axis=scope.get_value<std::string>("axis");
        const auto dim=std::string("XYZ").find(axis);
        const auto lower_dim=std::string("xyz").find(axis);
        if(axis.size()!=1 || (dim==std::string::npos && lower_dim==std::string::npos))
            throw std::invalid_argument("project axis must be X, Y or Z");
        const size_t d=dim==std::string::npos ? lower_dim : dim;
        const int direction=scope.get_value<int>("direction");
        if(direction!=-1 && direction!=1)
            throw std::invalid_argument("project direction must be -1 or +1");
        bit_t format;
        std::unique_ptr<chunked_voxel_storage> output(input->empty_copy_as(&format));
        if(input->count()) {
            const auto plane=input->bounds()[direction>0 ? 1 : 0].get(d);
            for(const auto& position:*input) {
                auto projected=position;
                projected.get(d)=plane;
                output->Set(projected);
            }
        }
        return output.release();
    }
};

#include "scalar_fields.h"

class op_extract_scalar : public voxel_operation {
public:
    const std::vector<argument_spec>& arg_names() const {
        static const std::vector<argument_spec> names{{true,"input","voxels"},{true,"field","string"}};
        return names;
    }
    symbol_value invoke(const scope_map& scope) const {
        auto* input=scope.get_value<chunked_voxel_storage*>("input");
        const auto field=voxel_scalars::field_index(input->value_type(),scope.get_value<std::string>("field"));
        voxel_float32_t format;
        std::unique_ptr<chunked_voxel_storage> output(input->empty_copy_as(&format));
        for(const auto& p:*input) voxel_scalars::write(output.get(),p,voxel_scalars::read(input,p,field));
        return output.release();
    }
};

template<char Operation> class op_elemwise : public voxel_operation {
public:
    const std::vector<argument_spec>& arg_names() const {
        static const std::vector<argument_spec> names{{true,"a","voxels"},{true,"b","voxels"}};
        return names;
    }
    symbol_value invoke(const scope_map& scope) const {
        auto* a=scope.get_value<chunked_voxel_storage*>("a");
        auto* b=scope.get_value<chunked_voxel_storage*>("b");
        voxel_scalars::field_index(a->value_type(),"value");
        voxel_scalars::field_index(b->value_type(),"value");
        if(a->voxel_size()!=b->voxel_size() || !(a->origin()==b->origin()).all() ||
                !(a->extents()==b->extents()).all())
            throw std::invalid_argument("Elementwise grids must have identical origins, extents and voxel sizes");
        voxel_float32_t format;
        std::unique_ptr<chunked_voxel_storage> output(a->empty_copy_as(&format));
        // Operate on common support. Undefined divisions and nonfinite/overflow
        // results are omitted; finite zero results remain occupied.
        for(const auto& p:*a) {
            if(!b->Get(p)) continue;
            const double x=voxel_scalars::read(a,p),y=voxel_scalars::read(b,p);
            double value;
            if constexpr(Operation=='+') value=x+y;
            if constexpr(Operation=='-') value=x-y;
            if constexpr(Operation=='*') value=x*y;
            if constexpr(Operation=='/') { if(y==0) continue; value=x/y; }
            if(std::isfinite(value) && std::isfinite(float(value))) voxel_scalars::write(output.get(),p,value);
        }
        return output.release();
    }
};

class op_filter : public voxel_operation {
public:
    const std::vector<argument_spec>& arg_names() const {
        static const std::vector<argument_spec> names{{true,"input","voxels"},
            {false,"equal","length"},{false,"less","length"},
            {false,"more","length"},{false,"field","string"}};
        return names;
    }
    symbol_value invoke(const scope_map& scope) const {
        auto* input=scope.get_value<chunked_voxel_storage*>("input");
        const auto field=scope.get_value_or<std::string>("field","value");
        const auto index=voxel_scalars::field_index(input->value_type(),field);
        boost::optional<double> equal,less,more;
        auto threshold=[&](const char* name,boost::optional<double>& result) {
            if(!scope.has(name)) return;
            try { result=get_value_<int>(scope.at(name)); }
            catch(const boost::bad_get&) { result=get_value_<double>(scope.at(name)); }
            if(!std::isfinite(*result)) throw std::invalid_argument("filter thresholds must be finite");
        };
        threshold("equal",equal); threshold("less",less); threshold("more",more);
        if(!equal && !less && !more) throw std::invalid_argument("filter requires equal, less or more");
        std::unique_ptr<chunked_voxel_storage> output(input->empty_copy());
        for(const auto& position:*input) {
            const double value=voxel_scalars::read(input,position,index);
            if(!std::isfinite(value) || (equal && value!=*equal) || (less && value>=*less) || (more && value<=*more)) continue;
            voxel_value_buffer buffer{};
            input->Get(position,buffer.data()); output->Set(position,buffer.data());
        }
        return output.release();
    }
};

class op_filter_normal : public voxel_operation {
public:
    const std::vector<argument_spec>& arg_names() const {
        static const std::vector<argument_spec> names{{true,"input","voxels"},
            {true,"nx","length"},{true,"ny","length"},
            {true,"nz","length"},{true,"tol","length"}};
        return names;
    }
    symbol_value invoke(const scope_map& scope) const {
        auto* input=scope.get_value<chunked_voxel_storage*>("input");
        if(!input || !input->has_value_type(normal_and_curvature_t{}))
            throw std::invalid_argument("filter_normal requires a normal/curvature grid");
        auto number=[&](const char* name) -> double {
            try { return get_value_<int>(scope.at(name)); }
            catch(const boost::bad_get&) { return get_value_<double>(scope.at(name)); }
        };
        std::array<double,3> direction{number("nx"),number("ny"),number("nz")};
        const double tol=number("tol");
        if(!std::isfinite(tol) || tol<0 || tol>1)
            throw std::invalid_argument("filter_normal tol must be finite and between 0 and 1");
        double scale=0;
        for(const auto v:direction) {
            if(!std::isfinite(v)) throw std::invalid_argument("filter_normal direction must be finite and nonzero");
            scale=std::max(scale,std::abs(v));
        }
        if(scale==0) throw std::invalid_argument("filter_normal direction must be finite and nonzero");
        double length=0;
        for(auto& v:direction) { v/=scale; length+=v*v; }
        length=std::sqrt(length);
        for(auto& v:direction) v/=length;
        std::unique_ptr<chunked_voxel_storage> output(input->empty_copy());
        for(const auto& position:*input) {
            normal_and_curvature_t::storage_type packed;
            input->Get(position,&packed);
            if(packed.nxyz_curv[0]==0 && packed.nxyz_curv[1]==0 && packed.nxyz_curv[2]==0) continue;
            const auto normal=packed.convert<double>();
            double dot=0;
            for(size_t a=0;a<3;++a) dot+=direction[a]*normal.nxyz_curv[a];
            if(std::abs(dot)<tol) output->Set(position,&packed);
        }
        return output.release();
    }
};

template <typename T, typename Storage = chunked_voxel_storage>
class op_geom : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" }, { true, "dx", "length" },{ true, "dy", "length" },{ true, "dz", "length" }, { false, "until", "voxels" }, { false, "max", "integer" } };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* voxels = scope.get_value<Storage*>("input");

		int dx = scope.get_length("dx");
		int dy = scope.get_length("dy");
		int dz = scope.get_length("dz");

		Storage* until = nullptr;
		try {
			until = scope.get_value<Storage*>("until");
		} catch (scope_map::not_in_scope&) { }

		boost::optional<int> max_depth;
		try {
			max_depth = scope.get_value<int>("max");
		} catch (scope_map::not_in_scope&) {}

		T s;
		s.until = until;
		s.max_depth = max_depth;
		return s(voxels, dx, dy, dz);
	}
};

template <typename Storage = chunked_voxel_storage>
class op_shift: public op_geom<shift, Storage> {};
template <typename Storage = chunked_voxel_storage>
class op_sweep : public op_geom<sweep, Storage> {};
template <typename Storage = chunked_voxel_storage>
class op_collapse : public op_geom<collapse, Storage> {};
template <typename Storage = chunked_voxel_storage>
class op_collapse_count : public op_geom<collapse_count, Storage> {};

template <typename Pred, typename Storage = chunked_voxel_storage>
class op_compare : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		// @todo this needs to be expanded to other types for rhs eventually
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" }, { true, "rhs", "integer"} };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		auto* voxels = scope.get_value<Storage*>("input");
		auto rhs = (uint32_t)scope.get_value<int>("rhs");
		
		bit_t fmt;
		auto result = voxels->empty_copy_as(&fmt);
		uint32_t val;

		for (auto& pos : *voxels) {
			voxels->Get(pos, &val);
			if (Pred()(val, rhs)) {
				result->Set(pos);
			}
		}

		return result;
	}
};

template <typename Storage = chunked_voxel_storage>
class op_greater : public op_compare<std::greater<size_t>, Storage> {};
template <typename Storage = chunked_voxel_storage>
class op_less : public op_compare<std::less<size_t>, Storage> {};

template <typename Storage = chunked_voxel_storage>
class op_traverse : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" }, { true, "seed", "voxels" }, { false, "depth", "length" }, { false, "connectedness", "integer" }, {false, "type", "string"} };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* voxels = scope.get_value<Storage*>("input");
		Storage* seed = scope.get_value<Storage*>("seed");

		{
			auto acvs_voxels = voxels;
			auto acvs_seed = seed;

			if (!acvs_voxels || !acvs_seed) {
				throw std::runtime_error("Traversal operations are not supported on non-chunked storage");
			}

			if (!(acvs_voxels->grid_offset() == acvs_seed->grid_offset()).all()) {
				throw std::runtime_error("Traversal operations on unaligned voxel grids are not supported");
			}
		}

		boost::optional<double> max_depth;
		try {
			max_depth = scope.get_length("depth");
		} catch (scope_map::not_in_scope&) {
			// traversal with unconstrained depth
		}

		bool use_value = scope.has("type") && scope.get_value<std::string>("type") == "uint";

		int C = 6;
		try {
			C = scope.get_value<int>("connectedness");
		} catch (scope_map::not_in_scope&) {
			// default 6 connectedness
		}

		if (C != 6 && C != 26) {
			throw std::runtime_error("Connectedness should be 6 or 26");
		}

		if (use_value && C != 26) {
			throw std::runtime_error("Connectedness should be 26 when using value");
		}

		Storage* output;
		if (use_value) {
			voxel_uint32_t fmt;
			output = voxels->empty_copy_as(&fmt);
		} else {
			output = voxels->empty_copy();
		}
		
		visitor<6> v6;
		visitor<26> v26;
		v6.max_depth = max_depth;
		v26.max_depth = max_depth;

		uint32_t val;

		const auto extent=voxels->extents();
		voxel_progress::reporter progress("domain",double(extent.get(0))*extent.get(1)*extent.get(2));
		double visited=0;
		auto callback = [this, output, &v26, &val, &use_value, &progress, &visited](const tagged_index& pos) {
			const double cs=output->chunk_size();
			visited += pos.which == tagged_index::VOXEL ? 1. : cs*cs*cs;
			progress.update(visited);
			if (use_value) {
				val = v26.depth * 10. + 1;
				output->Set(pos.pos, &val);
			} else if (pos.which == tagged_index::VOXEL) {
				output->Set(pos.pos);
			} else {
				(output)->create_constant(pos.pos, 1U);
			}
		};

		// Type erasure to get a runtime argument into a template arg.
		std::function<void(decltype(callback), decltype(voxels), decltype(seed))> run_visitor;

		if (C == 6) {	
			run_visitor = std::ref(v6);
		} else {
			run_visitor = std::ref(v26);
		}

		run_visitor(callback, voxels, seed);
		progress.finish();

		return output;
	}
};

template <typename Storage = chunked_voxel_storage>
class op_hierarchical_traversal_indexed : public voxel_operation {
public:
    const std::vector<argument_spec>& arg_names() const {
        static const std::vector<argument_spec> names{
            {true,"input","voxels"}, {true,"vertices","buffer"}, {true,"indices","buffer"},
            {true,"seed","voxels"}, {false,"factor","integer"}, {false,"levels","integer"},
            {false,"vertex_type","string"}, {false,"index_type","string"}, {false,"epsilon","real"},
            {false,"execution_mode","string"}, {false,"backend","string"}, {false,"device","integer"},
            {false,"ranges","buffer"}};
        return names;
    }
    symbol_value invoke(const scope_map& scope) const {
        const int factor = scope.get_value_or<int>("factor",2);
        const int levels = scope.get_value_or<int>("levels",1);
        if (factor < 2 || levels < 0) throw std::invalid_argument("factor must be >= 2 and levels must be >= 0");
        hierarchical_traversal_options options;
        options.factor = size_t(factor);
        options.levels = size_t(levels);
        options.epsilon = scope.get_value_or<double>("epsilon",0.);
        options.voxelizer = select_voxelizer(
            scope.get_value_or<std::string>("execution_mode","two_pass"),
            scope.get_value_or<std::string>("backend","cpu"),
            scope.get_value_or<int>("device",0));
        const auto triangles = decode_indexed_geometry(scope.get_value<binary_buffer>("vertices"),
            scope.get_value<binary_buffer>("indices"),scope.get_value_or<std::string>("vertex_type",""),
            scope.get_value_or<std::string>("index_type",""));
        arena_vector<indexed_triangle_range> ranges;
        if(scope.has("ranges")) {
            ranges=decode_indexed_ranges(scope.get_value<binary_buffer>("ranges"),triangles);
            options.ranges=ranges;
        }
        return hierarchical_traversal(triangles,*scope.get_value<Storage*>("input"),
            *scope.get_value<Storage*>("seed"),options).release();
    }
};

#ifdef WITH_OCCT
template <typename Storage = chunked_voxel_storage>
class op_hierarchical_traversal : public voxel_operation {
public:
    const std::vector<argument_spec>& arg_names() const {
        static const std::vector<argument_spec> names{
            {true,"input","voxels"}, {true,"surfaces","surfaceset"}, {true,"seed","voxels"},
            {false,"factor","integer"}, {false,"levels","integer"},
            {false,"execution_mode","string"}, {false,"backend","string"}, {false,"device","integer"}};
        return names;
    }
    symbol_value invoke(const scope_map& scope) const {
        const int factor = scope.get_value_or<int>("factor",2);
        const int levels = scope.get_value_or<int>("levels",1);
        if (factor < 2 || levels < 0) throw std::invalid_argument("factor must be >= 2 and levels must be >= 0");
        hierarchical_traversal_options options;
        options.factor = size_t(factor);
        options.levels = size_t(levels);
        options.voxelizer = select_voxelizer(
            scope.get_value_or<std::string>("execution_mode",scope.get_value_or<std::string>("EXECUTION_MODE","single_pass")),
            scope.get_value_or<std::string>("backend",scope.get_value_or<std::string>("VOXEL_BACKEND","cpu")),
            scope.get_value_or<int>("device",scope.get_value_or<int>("VOXEL_DEVICE",0)));
        std::vector<std::array<std::array<double, 3>, 3>> triangles;
        if (options.levels)
            for (const auto& shape : *scope.get_value<geometry_collection_t*>("surfaces"))
                append_voxel_triangles(shape.second,triangles);
        return hierarchical_traversal(triangles,*scope.get_value<Storage*>("input"),
                                      *scope.get_value<Storage*>("seed"),options).release();
    }
};
#endif // WITH_OCCT

template <typename Storage = chunked_voxel_storage>
class op_constant_like : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" }, { true, "value", "integer" }, { false, "type", "string"} };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* voxels = scope.get_value<Storage*>("input");
		int value = scope.get_value<int>("value");

		Storage* output;

		if (scope.has("type")) {
			if (scope.get_value<std::string>("type") == "uint") {
				voxel_uint32_t fmt;
				output = voxels->empty_copy_as(&fmt);
			} else if (scope.get_value<std::string>("type") == "bit") {
				bit_t fmt;
				output = voxels->empty_copy_as(&fmt);
			} else {
				throw std::runtime_error("not implemented");
			}			
		} else {
			output = voxels->empty_copy();
		}

		if (value == 1) {
			auto i = make_vec<size_t>(0U, 0U, 0U);
			auto j = output->num_chunks();
			BEGIN_LOOP2(i, j)
				output->create_constant(ijk, 1);
			END_LOOP;
		}
		return output;
	}
};

template <typename Storage = chunked_voxel_storage>
class op_copy : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" }, { false, "type", "string"} };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* voxels = scope.get_value<Storage*>("input");

		Storage* output;

		if (scope.has("type")) {
			if (scope.get_value<std::string>("type") == "uint") {
				voxel_uint32_t fmt;
				output = voxels->copy_as(&fmt);
			} else if (scope.get_value<std::string>("type") == "bit") {
				bit_t fmt;
				output = voxels->copy_as(&fmt);
			} else {
				throw std::runtime_error("not implemented");
			}
		} else {
			output = voxels->copy();
		}

		return output;
	}
};

template <typename Storage = chunked_voxel_storage>
class op_repeat_slice : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" }, {true, "axis", "integer"}, {true, "location", "real"}, {true, "repetitions", "integer"} };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		auto voxels = scope.get_value<Storage*>("input");
		
		auto grid_offset = voxels->grid_offset();
		auto num_chunks = voxels->num_chunks();

		auto axis = scope.get_value<int>("axis");
		auto location = scope.get_value<double>("location");
		auto repetitions = scope.get_value<int>("repetitions");
		size_t location_i = (size_t) std::floor((location - voxels->origin().get(axis)) / voxels->voxel_size());

		vec_n<3, size_t> offset = make_vec<size_t>(0, 0, 0);
		vec_n<3, size_t> offset_after_repeat = make_vec<size_t>(0, 0, 0);
		offset_after_repeat.get(axis) = (size_t)std::abs(repetitions);

		if (repetitions < 0) {
			size_t d = integer_ceil_div((size_t)-repetitions, voxels->chunk_size());
			grid_offset.get(axis) -= d;
			num_chunks.get(axis) += d;
			offset.get(axis) = d * voxels->chunk_size();
		} else if (repetitions > 0) {
			num_chunks.get(axis) += integer_ceil_div((size_t)repetitions, voxels->chunk_size());
		}

		Storage* output = new Storage(
			grid_offset,
			voxels->voxel_size(),
			voxels->chunk_size(),
			num_chunks
		);

		for (auto it = voxels->begin(); it != voxels->end(); ++it) {
			if ((*it).get(axis) < location_i) {
				if (repetitions < 0) {
					output->Set(offset + (*it) - offset_after_repeat);
				} else {
					output->Set(offset + (*it));
				}
			} else if ((*it).get(axis) == location_i) {
				auto ijk = offset + (*it);
				if (repetitions < 0) {
					ijk -= offset_after_repeat;
				}
				for (size_t i = 0; i <= (size_t) std::abs(repetitions); ++i) {
					auto ijk2 = ijk;
					ijk2.get(axis) += i;
					output->Set(ijk2);
				}
			} else { // greater than
				if (repetitions < 0) {
					output->Set(offset + (*it));
				} else {
					output->Set(offset + (*it) + offset_after_repeat);
				}
			}
		}

		return output;
	}
};

#ifdef WITH_IFC

namespace {
	class instance_by_attribute_map_filter {
	public:
		typedef std::vector<std::pair<std::string, std::string> > values_t;
	private:
		values_t attr_pattern_;
	public:
		instance_by_attribute_map_filter(const values_t& pattern)
			: attr_pattern_(pattern)
		{}

		bool operator()(const express::entity& inst) const {
			for (auto& p : attr_pattern_) {
				auto idx = inst.declaration().as_entity()->attribute_index(p.first);
				if (idx == -1) {
					throw std::runtime_error(inst.declaration().name() + " has no attribute " + p.first);
				}
				auto attr = inst.get_attribute_value(idx);
				if (attr.isNull()) {
					return false;
				}
				if (attr.type() == ifcopenshell::Argument_DOUBLE) {
					auto op = p.second.at(0);
					auto v = p.second.substr(1);
					auto attr_type = inst.declaration().as_entity()->attribute_by_index(idx);
					double d0 = attr;
					if (attr_type->type_of_attribute()->is("IfcLengthMeasure")) {
						d0 *= inst.file()->get_unit("LENGTHUNIT").second;
					}
					auto d1 = boost::lexical_cast<double>(v);
					if (op == '<') {
						if (!(d0 < d1)) {
							return false;
						}
					} else if (op == '>') {
						if (!(d0 > d1)) {
							return false;
						}
					} else if (op == '=') {
						if (!(d0 == d1)) {
							return false;
						}
					} else {
						throw std::runtime_error("Invalid binary predicate " + p.second);
					}
				} else {
					throw std::runtime_error("Not implemented");
				}
			}

			return true;
		}
	};

	// @todo this is a very minimal implementation for specific cases
	class instance_by_property_map_filter {
	public:
		typedef std::vector<std::pair<std::string, function_arg_value_type> > values_t;
	private:
		values_t attr_pattern_;
	public:
		instance_by_property_map_filter(const values_t& pattern)
			: attr_pattern_(pattern)
		{}

		bool operator()(const express::entity& inst) const {
			for (auto& p : attr_pattern_) {
				auto rels = inst.get_inverse("IsDefinedBy");
				bool has_match = false;
				if (!rels.empty()) {
					for (auto& rel : rels) {
						if (rel.declaration().is("IfcRelDefinesByProperties")) {
							express::base pset = rel.template as<express::entity>().get("RelatingPropertyDefinition");
							if (pset.declaration().is("IfcPropertySet")) {
								instance_list_t props = pset.template as<express::entity>().get("HasProperties");
								for (auto& prop : props) {
									if (prop.declaration().is("IfcPropertySingleValue")) {
										auto name = (std::string) prop.template as<express::entity>().get("Name");
										/*
										// In the voxelfile grammer we can also have keywords starting with an alpha character
										// so for the string comparison we need to trim off any others.
										auto it = std::find_if(name.begin(), name.end(), [](char c) { return std::isalpha(c); });
										if (it == name.end()) {
											return false;
										}
										name = name.substr(std::distance(name.begin(), it));
										*/

										std::replace_if(name.begin(), name.end(), [](char c) { return std::isdigit(c); }, 'n');

										if (name == p.first) {
											has_match = true;
											express::base val = prop.template as<express::entity>().get("NominalValue");
											auto val_attr = val.get_attribute_value(0);
											if (val_attr.type() == ifcopenshell::Argument_BOOL) {
												auto v_ifc = (bool)val_attr;
												int v_filter = 0;
												try {
													v_filter = boost::get<int>(p.second);
												} catch (boost::bad_get&) {
													return false;
												}
												bool match = (v_ifc ? 1 : 0) == v_filter;
												if (!match) {
													return false;
												}
											} else if (val_attr.type() == ifcopenshell::Argument_STRING) {
												auto v_ifc = (std::string)val_attr;
												std::string v_filter;
												try {
													v_filter = boost::get<std::string>(p.second);
												} catch (boost::bad_get&) {
													return false;
												}
												bool match = v_ifc == v_filter;
												if (!match) {
													return false;
												}
											} else {
												return false;
											}
										}
									}
								}
							}
						}
					}
				}

				if (!has_match) {
					return false;
				}
			}
			
			return true;
		}
	};
}

template <typename Storage = chunked_voxel_storage>
class op_create_attr_filter : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "ifcfile" } };
		return nm_;
	}
	bool catch_all() const {
		return true;
	}
	bool only_local() const {
		return true;
	}
	symbol_value invoke(const scope_map& scope) const {
		static std::set<std::string> to_exclude{ "input" };
		filtered_files_t ifc_files_copy = scope.get_value<filtered_files_t>("input");
		instance_by_attribute_map_filter::values_t vs;
		for (auto& p : scope) {
			if (to_exclude.find(p.first) == to_exclude.end()) {
				auto s = boost::get<std::string>(boost::get<function_arg_value_type>(p.second));
				vs.push_back({ p.first, s });
			}
		}
		ifc_files_copy.filter = instance_by_attribute_map_filter(vs);
		return ifc_files_copy;
	}
};

template <typename Storage = chunked_voxel_storage>
class op_create_prop_filter : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "ifcfile" } };
		return nm_;
	}
	bool catch_all() const {
		return true;
	}
	bool only_local() const {
		return true;
	}
	symbol_value invoke(const scope_map& scope) const {
		static std::set<std::string> to_exclude{ "input" };
		filtered_files_t ifc_files_copy = scope.get_value<filtered_files_t>("input");
		instance_by_property_map_filter::values_t vs;
		for (auto& p : scope) {
			if (to_exclude.find(p.first) == to_exclude.end()) {
				auto s = boost::get<function_arg_value_type>(p.second);
				vs.push_back({ p.first, s });
			}
		}
		ifc_files_copy.filter = instance_by_property_map_filter(vs);
		return ifc_files_copy;
	}
};

#endif

template <typename Storage = chunked_voxel_storage>
class op_mesh : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" }, { true, "filename", "string"}, {false, "use_value", "integer"}, {false, "with_components", "integer"}, { false, "groups", "voxels" }, { false, "with_vertex_normals", "integer" } };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		auto voxels = scope.get_value<Storage*>("input");
		auto use_value = scope.get_value_or<int>("use_value", -1);
		auto with_components = scope.get_value_or<int>("with_components", -1);
		auto filename = scope.get_value<std::string>("filename");
		auto with_vertex_normals = scope.get_value_or<int>("with_vertex_normals", -1) == 1;

		auto groups = scope.get_value_or<Storage*>("groups", nullptr);

		std::ofstream ofs(filename.c_str());

		if (groups) {
			obj_export_helper helper(ofs);
			std::map<uint32_t, size_t> counts;
			group_by(groups, voxels, [&helper, &ofs](uint32_t id, Storage* c) {
				ofs << "g id-" << id << "\n";
				(c)->obj_export(helper, false, false);
			}
#ifdef OLD_GROUP_BY
			, scope.get_value_or<int>("THREADS", 1)
#else
			, counts
#endif
			);
		} else {

			if (voxels->has_value_type(bit_t{})) {
				(voxels)->obj_export(ofs, with_components != 0, false, with_vertex_normals);
			} else {
				(voxels)->obj_export(ofs, with_components != 0 && use_value != 1, use_value == 1, with_vertex_normals);
			}
		}
		symbol_value v;
		return v;
	}
};

#ifdef WITH_OCCT
template <int sweep_or_move, typename Storage = chunked_voxel_storage>
class op_local_sweep : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "surfaceset" }, { true, "dx", "real"}, { true, "dy", "real"}, { true, "dz", "real"}, {false, "VOXELSIZE", "real"} };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		geometry_collection_t* surfaces = scope.get_value<geometry_collection_t*>("input");
		auto dx = scope.get_value<double>("dx");
		auto dy = scope.get_value<double>("dy");
		auto dz = scope.get_value<double>("dz");
		auto vs = scope.get_value<double>("VOXELSIZE");

		auto l = gp_Vec(dx, dy, dz).Magnitude();
		size_t n = (size_t)std::ceil(l / vs);
		double stp = l / n;
		
		auto copy = new geometry_collection_t;
		// note n inclusive
		for (int i = sweep_or_move == 0 ? 0 : n; i <= n; ++i) {
			auto s = copy->size();
			copy->insert(copy->end(), surfaces->begin(), surfaces->end());
			if (i == 0) {
				// no sense in applying the zero length translation
				continue;
			}
			for (auto it = copy->begin() + s; it != copy->end(); ++it) {
				gp_Trsf trsf;
				trsf.SetTranslation(gp_Vec(dx * stp * i, dy * stp * i, dz * stp * i));

				it->second.Location(
					it->second.Location().Transformation() * trsf
				);
			}
		}
		return copy;
	}
};

#endif // WITH_OCCT

namespace {
	void export_csv_or_obj(int mode, chunked_voxel_storage* voxels, const std::string& filename) {
		std::ofstream ofs(filename.c_str());

		bool use_value = mode == 0 && (voxels->has_value_type(voxel_uint32_t{}) || voxels->has_value_type(normal_and_curvature_t{}));

		auto sz = voxels->voxel_size();
		auto szl = (long)voxels->chunk_size();
		auto left = voxels->grid_offset();

		uint32_t v;
		normal_and_curvature<int16_t> v2;

		std::string prefix = mode == 0 ? "" : "v ";
		std::string sep = mode == 0 ? "," : " ";

		for (auto ijk : *voxels) {
			if (use_value) {
				voxels->Get(ijk, voxels->has_value_type(voxel_uint32_t{}) ? (void*)&v : (void*)&v2);
				if (v == 0) {
					// @todo why is this needed?
					continue;
				}
			}

			auto xyz = (ijk.as<long>() + left * szl).as<double>() * sz;

			ofs << prefix
				<< xyz.get<0>() << sep
				<< xyz.get<1>() << sep
				<< xyz.get<2>();

			if (use_value) {
				if (voxels->has_value_type(voxel_uint32_t{})) {
					ofs << sep << v;
				} else {
					auto v3 = v2.convert<float>();
					ofs << sep << v3.nxyz_curv[0] << sep
						<< v3.nxyz_curv[1] << sep
						<< v3.nxyz_curv[2] << sep
						<< v3.nxyz_curv[3];
				}
			}

			ofs << "\n";
		}
	}
}

template <int mode=0, typename Storage = chunked_voxel_storage>
class op_export_csv : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" }, { true, "filename", "string"} };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		auto voxels = scope.get_value<Storage*>("input");
		auto filename = scope.get_value<std::string>("filename");
		
		export_csv_or_obj(mode, voxels, filename);

		symbol_value v_null;
		return v_null;
	}
};

template <typename Storage = chunked_voxel_storage>
class op_component_foreach : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = component_search_arguments({ { true, "input", "voxels" }, { true, "function", "string"}, { true, "argument", "string"} });
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		Storage* voxels = scope.get_value<Storage*>("input");
		const std::string& function_name = scope.get_value<std::string>("function");
		const std::string& argument_name = scope.get_value<std::string>("argument");

		auto fn = [&scope, &function_name, &argument_name](Storage* c) {
			std::cout << "Component " << c->count() << std::endl;
			auto scope_copy = scope;
			scope_copy.functions = scope.functions;
			scope_copy[argument_name] = c;

			invoke_function_by_name(scope_copy, function_name);
		};

		const auto search = component_search_from_scope(scope);
		if (voxels->has_value_type(bit_t{}) || search.cube_size || search.manhattan_distance || search.euclidean_distance) {
			// Invoke by connected component traversal

			connected_components(voxels, fn, search);
		} else if (voxels->has_value_type(voxel_uint32_t{})) {
			// Invoke by uint32 value groups

			// @todo eliminate overlap with group_by()

			uint32_t v;
			static bit_t fmt;

			std::map<uint32_t, Storage*> map;

			for (auto& ijk : *voxels) {
				voxels->Get(ijk, &v);
				if (v == 0) {
					continue;
				}
				Storage* r;
				auto it = map.find(v);
				if (it == map.end()) {
					map.insert({ v, r = voxels->empty_copy_as(&fmt) });
				} else {
					r = it->second;
				}
				r->Set(ijk);
			}

			for (auto& r : map) {
				fn(r.second);
				delete r.second;
			}
		}

		symbol_value v;
		return v;
	}
};

template <typename Storage = chunked_voxel_storage, bool Eigenvalues=false>
class op_normal_estimate : public voxel_operation {
public:
    const std::vector<argument_spec>& arg_names() const {
        static std::vector<argument_spec> names = {{true, "input", "voxels"}, {true, "max_depth", "integer"},
            {false,"neighbourhood","string"}};
        return names;
    }
    symbol_value invoke(const scope_map& scope) const {
        const auto mode=scope.get_value_or<std::string>("neighbourhood","topological");
        if(mode!="topological" && mode!="window")
            throw std::invalid_argument("neighbourhood must be topological or window");
        return voxel_normals::estimate<Eigenvalues>(scope.get_value<Storage*>("input"),
            scope.get_value<int>("max_depth"), std::max(1, scope.get_value_or<int>("THREADS", 1)),
            mode=="window"?voxel_normals::neighbourhood::window:voxel_normals::neighbourhood::topological).release();
    }
};

template <typename Storage = chunked_voxel_storage>
class op_dimensionality_estimate : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { 
			{true, "input", "voxels" }, 
			{false, "max_depth", "integer"}, 
			{false, "max_depth_2", "integer"}, 
			{false, "distance_2", "real"}, 
			{false, "neighbourhood_size", "integer"}, 
			{false, "reposition", "integer"},

			{false, "inward_distance_approximate", "integer"},
			{false, "inward_distance_skip", "integer"},
			{false, "subsampling_factor", "integer"}		
		};
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		static normal_and_curvature_t fmt;
		normal_and_curvature<int16_t> v;

		auto voxels = scope.get_value<Storage*>("input");
		auto result = voxels->empty_copy_as(&fmt);

		boost::optional<int> max_depth, max_depth_2, neighbourhood_size;
		boost::optional<double> distance_2;

		boost::optional<int> inward_distance_approximate, inward_distance_skip, subsampling_factor;

		try {
			max_depth = scope.get_value<int>("max_depth");
		} catch (scope_map::not_in_scope&) {}
		try {
			max_depth_2 = scope.get_value<int>("max_depth_2");
		} catch (scope_map::not_in_scope&) {}
		try {
			neighbourhood_size = scope.get_value<int>("neighbourhood_size");
		} catch (scope_map::not_in_scope&) {}
		try {
			distance_2 = scope.get_value<double>("distance_2");
		} catch (scope_map::not_in_scope&) {}

		try {
			inward_distance_approximate = scope.get_value<int>("inward_distance_approximate");
		} catch (scope_map::not_in_scope&) {}
		try {
			inward_distance_skip = scope.get_value<int>("inward_distance_skip");
		} catch (scope_map::not_in_scope&) {}
		try {
			subsampling_factor = scope.get_value<int>("subsampling_factor");
			if (*subsampling_factor != 2) {
				throw std::runtime_error("Only subsampling_factor of 2 currently supported");
			}
		} catch (scope_map::not_in_scope&) {}

		if (!max_depth && !neighbourhood_size) {
			throw std::runtime_error("Either max_depth or neighbourhood_size needs to be provided");
		}

		if (inward_distance_approximate && !subsampling_factor) {
			throw std::runtime_error("inward_distance_approximate requires subsampling_factor to be set");
		}

		int reposition = scope.get_value_or<int>("reposition", 0) ? 2 : 1;

		uint32_t u32;
		Storage* topo_dist_from_exterior = nullptr;
		if (inward_distance_approximate || inward_distance_skip) {
			auto inverted = voxels->inverted();
			voxel_uint32_t fmt;
			topo_dist_from_exterior = voxels->empty_copy_as(&fmt);
			auto inner_shell = offset<>()(inverted);
			visitor<6> vis;
			vis([&vis, &topo_dist_from_exterior](const auto& pos) {
				uint32_t v = (uint32_t) vis.depth;
				topo_dist_from_exterior->Set(pos.pos, &v);
			}, voxels, inner_shell);
		}

		// scoped lock around setting result values
		auto result_set = [result](const vec_n<3>& ijk, normal_and_curvature<int16_t>* v) {
			static std::mutex m;
			std::lock_guard<std::mutex> lock{ m };
			result->Set(ijk, v);
		};

		// lambda wrapper around the 3-dim loop to
		// either call directly or invoke from worker
		// threads. In the last case the z-coord
		// of the voxel will be used to skip processing
		// within a thread based on the modelo with the
		// thread count.
		auto process = [
			&result_set, voxels, topo_dist_from_exterior, subsampling_factor,
			inward_distance_approximate, inward_distance_skip, reposition,
			neighbourhood_size, distance_2, max_depth, max_depth_2
		](const boost::optional<size_t>& num_threads = boost::none, const boost::optional<size_t>& thread_id = boost::none)
		{
			uint32_t u32;
			normal_and_curvature<int16_t> v;

			std::vector<float> coords;

			if (neighbourhood_size) {
				coords.reserve(*neighbourhood_size);
			} else if (max_depth) {
				auto box_dim = 1 + (*max_depth) * 2;
				coords.reserve(box_dim * box_dim * box_dim);
			}

			for (auto it = voxels->begin(); it != voxels->end(); ++it) {
				if (num_threads && thread_id && ((*it).template get<2>() % *num_threads) != *thread_id) {
					continue;
				}
				visitor<26> vis;

				auto seed = *it;

				static auto ONE_DIV_SQRT_THREE_F = 1.f / std::sqrt(3.f);

				if (inward_distance_approximate || inward_distance_skip) {
					bool has_value = false;
					topo_dist_from_exterior->Get(*it, &u32);
					if (inward_distance_skip && u32 >= *inward_distance_skip) {
						v.nxyz_curv = {
							(int16_t)(ONE_DIV_SQRT_THREE_F * (float)(std::numeric_limits<int16_t>::max() - 1)),
							(int16_t)(ONE_DIV_SQRT_THREE_F * (float)(std::numeric_limits<int16_t>::max() - 1)),
							(int16_t)(ONE_DIV_SQRT_THREE_F * (float)(std::numeric_limits<int16_t>::max() - 1)),
							0
						};
						has_value = true;
					}
					if (inward_distance_approximate && u32 >= *inward_distance_approximate) {
						auto modelo = ((*it) % (*subsampling_factor)) == 0;
						if (modelo.all()) {
						} else {
							v.nxyz_curv = { 0, 0, 0, 1 };
							has_value = true;
						}
					}

					if (has_value) {
						result_set(*it, &v);
						continue;
					}
				}

				for (int iter = 0; iter < reposition; ++iter) {

					int previous_coord_count = -1;
					int max_depth_guess = ((int)std::ceil(std::pow(26, 1. / 3) - 1)) / 2;

					while (true) {
						if (neighbourhood_size) {
							vis.max_depth = max_depth_guess;
						} else {
							vis.max_depth = iter == 1 && max_depth_2 ? max_depth_2 : max_depth;
						}

						coords.clear();

						vis([&coords, neighbourhood_size](const tagged_index& pos) {
							if (pos.which == tagged_index::VOXEL) {
								if (!neighbourhood_size || (coords.size() / 3 < *neighbourhood_size)) {
									coords.push_back(pos.pos.get(0));
									coords.push_back(pos.pos.get(1));
									coords.push_back(pos.pos.get(2));
								}
							} else {
								throw std::runtime_error("Unexpected");
							}
						}, voxels, seed);

						if (neighbourhood_size) {
							if (coords.size() / 3 == *neighbourhood_size) {
								break;
							}
							if (previous_coord_count == (int)coords.size()) {
								break;
							}
							if (max_depth) {
								if (*max_depth == max_depth_guess) {
									break;
								}
							}
							previous_coord_count = (int)coords.size();
						} else if (max_depth) {
							break;
						}

						++max_depth_guess;
					}

					auto points = Eigen::Map<Eigen::Matrix<float, 3, Eigen::Dynamic>>(coords.data(), 3, coords.size() / 3).transpose();

					if (reposition == 2 && iter == 0) {
#if 1
						auto mean = points.colwise().mean();
#elif 0
						// median
						Eigen::RowVector3f mean;
						size_t i = 0;
						for (const auto& c : points.colwise()) {
							std::vector<double> r;
							r.reserve(c.size());
							for (auto& v : c) {
								r.push_back(v);
							}
							std::sort(r.begin(), r.end());
							auto v = r.size() % 2 == 0
								? (r[(r.size() - 2) / 2] + r[(r.size() - 2) / 2 + 1]) / 2.
								: r[r.size() / 2];
							mean(i++) = v;
						}
#else
						// bounding box center
						auto mi = points.colwise().minCoeff();
						auto ma = points.colwise().maxCoeff();
						auto mean = (mi + ma) / 2.;
#endif

						// Find point in neighborhood closest to median
						auto minl = std::numeric_limits<double>::infinity();
						Eigen::RowVectorXf p;
						for (Eigen::Index row = 0; row < points.rows(); ++row) {
							const auto r = points.row(row);
							auto l = (r - mean).norm();
							if (l < minl) {
								minl = l;
								p = r;
							}
						}

						// Assign to seed to reposition neighborhood around found median
						seed.template get<0>() = (size_t)p.data()[0];
						seed.template get<1>() = (size_t)p.data()[1];
						seed.template get<2>() = (size_t)p.data()[2];

						// Continue within outer loop to restart traversal from new seed
						continue;
					}

					Eigen::MatrixXf centered = points.rowwise() - points.colwise().mean();

					if (distance_2) {
						auto norms = centered.rowwise().norm().array();
						auto mask = norms < (*distance_2);
						Eigen::MatrixXf filtered(mask.count(), centered.cols());
						size_t idx = 0;
						for (size_t i = 0; i < mask.size(); ++i) {
							if (mask(i)) {
								filtered.row(idx++) = centered.row(i);
							}
						}
						centered = filtered;
					}

					Eigen::MatrixXf cov = centered.adjoint() * centered;
					Eigen::SelfAdjointEigenSolver<Eigen::MatrixXf> eig(cov);

					std::array<double, 3> norm_eigv = {
						eig.eigenvalues().data()[0] / eig.eigenvalues().norm(),
						eig.eigenvalues().data()[1] / eig.eigenvalues().norm(),
						eig.eigenvalues().data()[2] / eig.eigenvalues().norm()
					};

					v.nxyz_curv = {
						(int16_t)(norm_eigv[0] * (float)(std::numeric_limits<int16_t>::max() - 1)),
						(int16_t)(norm_eigv[1] * (float)(std::numeric_limits<int16_t>::max() - 1)),
						(int16_t)(norm_eigv[2] * (float)(std::numeric_limits<int16_t>::max() - 1)),
						0
					};

					result_set(*it, &v);
				}
			}
		};

		boost::optional<size_t> threads;
		if (scope.has("THREADS")) {
			int t = scope.get_value<int>("THREADS");
			if (t > 1) {
				threads = (size_t)t;
			}
		}
		if (threads) {
			std::vector<std::thread> ts;
			ts.reserve(*threads);
			for (size_t i = 0; i < *threads; ++i) {
				ts.emplace_back(std::thread([&process, threads, i](){
					process(threads, i);
				}));
			}
			for (auto jt = ts.begin(); jt != ts.end(); ++jt) {
				jt->join();
			}
		} else {
			process();
		}

		if (inward_distance_approximate) {
			for (auto it = voxels->begin(); it != voxels->end(); ++it) {
				result->Set(*it, &v);
				if (v.nxyz_curv == decltype(v.nxyz_curv){ 0, 0, 0, 1 }) {
					auto mod = (*it) % 2;
					vec_n<3, float> accum;
					float n_accum = 0;
					for (int di = mod.template get<0>() ? -1 : 0; di < (mod.template get<0>() ? 2 : 1); ++di) {
						for (int dj = mod.template get<1>() ? -1 : 0; dj < (mod.template get<1>() ? 2 : 1); ++dj) {
							for (int dk = mod.template get<2>() ? -1 : 0; dk < (mod.template get<2>() ? 2 : 1); ++dk) {
								if (di == 0 && dj == 0 && dk == 0) {
									continue;
								}
								auto ijk = (*it).template as<long>() + make_vec<long>(di, dj, dk);
								if ((ijk > 0).all() && (ijk.template as<size_t>() < voxels->extents()).all()) {
									auto ijk_unsigned = ijk.template as<size_t>();
									if (voxels->Get(ijk_unsigned)) {
										result->Get(*it, &v);
										auto vf = v.template convert<float>();
										accum += make_vec<float>(vf.nxyz_curv[0], vf.nxyz_curv[1], vf.nxyz_curv[2]);
										n_accum += 1;
									}
								}
							}
						}
					}
					if (n_accum) {
						accum /= n_accum;
						v.nxyz_curv = {
							(int16_t)(accum.template get<0>() * (float)(std::numeric_limits<int16_t>::max() - 1)),
							(int16_t)(accum.template get<1>()* (float)(std::numeric_limits<int16_t>::max() - 1)),
							(int16_t)(accum.template get<2>()* (float)(std::numeric_limits<int16_t>::max() - 1)),
							0
						};
						result->Set(*it, &v);
					} else {
						// ?
					}
				}
			}
		}

		return result;
	}
};

template <typename Storage = chunked_voxel_storage>
class op_segment : public voxel_operation {
public:
    const std::vector<argument_spec>& arg_names() const {
        static std::vector<argument_spec> names = {{true, "input", "voxels"}, {false, "angular_tolerance", "real"},
            {false, "max_curvature", "real"}, {false, "connectedness", "integer"}};
        return names;
    }
    symbol_value invoke(const scope_map& scope) const {
        return voxel_segments::segment(scope.get_value<Storage*>("input"),
            scope.get_value_or<double>("angular_tolerance", .1),scope.get_value_or<double>("max_curvature", .01),
            scope.get_value_or<int>("connectedness", 26)).release();
    }
};

template <typename Storage = chunked_voxel_storage>
class op_keep_neighbours : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" }, { true, "num_neighbours", "integer" }, { true, "connectivity", "integer" } };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		auto voxels = scope.get_value<Storage*>("input");
		auto result = voxels->empty_copy();
		const auto num_neighbours = (size_t) scope.get_value<int>("num_neighbours");
		const auto connectivity = scope.get_value<int>("connectivity");
		auto extents = voxels->extents().template as<long>();

		for (auto it = voxels->begin(); it != voxels->end(); ++it) {
			size_t num = 0;

			if (connectivity == 6) {

				for (size_t f = 0; f < 6; ++f) {
					vec_n<3, long> n;
					size_t normal = f / 2;
					size_t o0 = (normal + 1) % 3;
					size_t o1 = (normal + 2) % 3;
					size_t side = f % 2;
					n.get(normal) = side ? 1 : -1;
					if (it.neighbour(n)) {
						++num;
					}
				}

			} else {

				for (long i = -1; i <= 1; ++i) {
					for (long j = -1; j <= 1; ++j) {
						for (long k = -1; k <= 1; ++k) {
							if (i == 0 && j == 0 && k == 0) {
								continue;
							}
							auto ijk2 = (*it).template as<long>() + make_vec<long>(i, j, k);
							if ((ijk2 >= 0).all() && (ijk2 < extents).all()) {
								if (voxels->Get(ijk2.template as<size_t>())) {
									++num;
								}
							}
						}
					}
				}

			}

			if (num >= num_neighbours) {
				result->Set(*it);
			}
		}

		return result;
	}
};


template <typename Storage = chunked_voxel_storage>
class op_count_neighbours : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "input", "voxels" }, { true, "connectivity", "integer" } };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		auto voxels = scope.get_value<Storage*>("input");
		voxel_uint32_t u32;
		auto result = voxels->empty_copy_as(&u32);
		const auto connectivity = scope.get_value<int>("connectivity");
		auto extents = voxels->extents().template as<long>();

		for (auto it = voxels->begin(); it != voxels->end(); ++it) {
			uint32_t num = 0;

			if (connectivity == 6) {

				for (size_t f = 0; f < 6; ++f) {
					vec_n<3, long> n;
					size_t normal = f / 2;
					size_t o0 = (normal + 1) % 3;
					size_t o1 = (normal + 2) % 3;
					size_t side = f % 2;
					n.get(normal) = side ? 1 : -1;
					if (it.neighbour(n)) {
						++num;
					}
				}

			} else {

				for (long i = -1; i <= 1; ++i) {
					for (long j = -1; j <= 1; ++j) {
						for (long k = -1; k <= 1; ++k) {
							if (i == 0 && j == 0 && k == 0) {
								continue;
							}
							auto ijk2 = (*it).template as<long>() + make_vec<long>(i, j, k);
							if ((ijk2 >= 0).all() && (ijk2 < extents).all()) {
								if (voxels->Get(ijk2.template as<size_t>())) {
									++num;
								}
							}
						}
					}
				}

			}

			result->Set(*it, &num);
		}

		return result;
	}
};

template <typename Storage = chunked_voxel_storage>
class op_set : public voxel_operation {
public:
	const std::vector<argument_spec>& arg_names() const {
		static std::vector<argument_spec> nm_ = { { true, "x", "length" }, { true, "y", "length" }, { true, "z", "length" }, { false, "input", "voxels" } };
		return nm_;
	}
	symbol_value invoke(const scope_map& scope) const {
		auto x = scope.get_length_f("x");
		auto y = scope.get_length_f("y");
		auto z = scope.get_length_f("z");
		Storage* vs;
		if (scope.has("input")) {
			vs = scope.get_value<Storage*>("input");
		} else {
			double vsize = scope.get_value<double>("VOXELSIZE");
			int cs = scope.get_value<int>("CHUNKSIZE");
			int t = scope.get_value<int>("THREADS");
			vs = new Storage(x - vsize * 8, y - vsize * 8, z - vsize * 8, vsize, 17, 17, 17, cs);
		}
		vec_n<3, size_t> ijk;
		vs->GetVoxelX(x, ijk.template get<0>());
		vs->GetVoxelY(y, ijk.template get<1>());
		vs->GetVoxelZ(z, ijk.template get<2>());
		vs->Set(ijk);
		return vs;
	}
};


template <typename T>
voxel_operation_entry* instantiate() {
	return new voxel_operation_entry(T{});
}

class symbol_value_assignment_visitor {
private:
	bool all_;
	symbol_value* v_;
	std::set<std::string> type_;
	const scope_map& context_;

	void assert_type(const std::string& t) const {
		if (all_) {
			return;
		} else if (type_.find(t) == type_.end()) {
			std::stringstream ss;
			ss << "Expected value of type ";
			bool first = true;
			for (auto& v : type_) {
				if (!first) {
					ss << " or ";
				}
				first = false;
				ss << v;
			}
			ss << ", got " << t;
			throw std::runtime_error(ss.str());
		}
	}

public:
	typedef void result_type;

	symbol_value_assignment_visitor(symbol_value* v, const std::string& type, const scope_map& context)
		: all_(false)
		, v_(v)
		, context_(context)
	{
		if (type == "*") {
			all_ = true;
		} else {
			boost::tokenizer<> t(type);
			for (auto& v : t) {
				type_.insert(v);
			}
		}
	}

void operator()(filtered_files_t const v) const {
	assert_type("ifcfile");
	(*v_) = v;
}

void operator()(geometry_collection_t* v) const {
	assert_type("surfaceset");
	(*v_) = v;
}

void operator()(chunked_voxel_storage* v) const {
	assert_type("voxels");
	(*v_) = v;
}

void operator()(const binary_buffer& v) const {
    assert_type("buffer");
    (*v_) = v;
}

void operator()(int v) const {
	assert_type("integer");
	(*v_) = v;
}

void operator()(double v) const {
	assert_type("real");
	(*v_) = v;
}

void operator()(const std::string& v) const {
	if (v.at(0) == '"') {
		assert_type("string");
		(*v_) = v.substr(1, v.size() - 2);
	} else {
		auto it = context_.find(boost::get<std::string>(v));
		if (it == context_.end()) {
			throw std::runtime_error("Not defined: " + boost::get<std::string>(v));
		}
		it->second.apply_visitor(*this);
	}
}

void operator()(const std::vector<std::string>& v) const {
	assert_type("sequence");
	(*v_) = v;
}

void operator()(const function_arg_value_type& v) const {
	v.apply_visitor(*this);
}

void operator()(const boost::blank&) const {
	// throw error?
}
};

class voxel_operation_runner {
public:
	const statement_type& statement_;
	boost::optional<std::function<void(float)>> application_progress_callback;
	bool silent = false;

	voxel_operation_runner(const statement_type& statement) :
		statement_(statement) {}

	symbol_value run(const statement_type& st, scope_map& context) {
		std::unique_ptr<voxel_operation_entry> op(voxel_operation_map::create(statement_.call().name()));
		op->application_progress_callback = application_progress_callback;
		op->silent = silent;

		bool has_keyword = false;
		std::map<std::string, function_arg_value_type> function_values;
		size_t position = 0;

		for (auto& arg : statement_.call().args()) {
			if (has_keyword && !arg.has_keyword()) {
				throw std::runtime_error("Keyword argument supplied after positional argument");
			}
			has_keyword = arg.has_keyword();
			if (has_keyword) {
				if (function_values.find(*arg.keyword()) != function_values.end()) {
					throw std::runtime_error("Value for " + *arg.keyword() + "supplied multiple times");
				}
				function_values[*arg.keyword()] = arg.value();
			} else {
				if (position >= op->arg_names().size()) {
					throw std::runtime_error("Too many positional arguments");
				}
				function_values[op->arg_names()[position].name] = arg.value();
			}
			position++;
		}

		scope_map function_value_symbols;

		for (auto& p : op->arg_names()) {
			if (function_values.find(p.name) == function_values.end()) {
                if (p.required && !op->argument_supplied(p,function_values)) {
					throw std::runtime_error("No value supplied for " + p.name);
				} else {
					continue;
				}
			}

            const auto type=!p.alias_for.empty() && p.type=="real" ? "integer|real" : p.type;
			symbol_value_assignment_visitor v(&function_value_symbols[p.name], type, context);
			function_values[p.name].apply_visitor(v);
		}

		for (auto& arg : statement_.call().args()) {
			if (arg.has_keyword() && function_value_symbols.find(*arg.keyword()) == function_value_symbols.end()) {
				if (op->catch_all()) {
					symbol_value_assignment_visitor v(&function_value_symbols[*arg.keyword()], "*", context);
					function_values[*arg.keyword()].apply_visitor(v);
				} else {
					throw std::runtime_error("Keyword argument " + *arg.keyword() + " unused");
				}
			}
		}

        op->normalize_arguments(function_value_symbols);
		if (!op->only_local()) {
			for (auto& p : context) {
				if(op->is_argument_alias(p.first)) continue;
				if (function_value_symbols.find(p.first) == function_value_symbols.end()) {
					function_value_symbols.insert(p);
				}
			}
		}

		auto r = op->invoke(function_value_symbols);

		if (statement_.call().name() == "free") {
			// @todo prevent double free, can this implementation be a bit better?
			// currently the call evaluation doesn't seem to have access to global scope
			context.erase(boost::get<std::string>(statement_.call().args().front().value()));
		}


		return r;
	}
};

scope_map run(const std::vector<statement_or_function_def>& statements, double size, size_t threads = 0, size_t chunk_size = 128, bool with_mesh = false, bool with_progress_on_cout = false, bool no_vox = false, bool with_point_cloud = false, const std::string& voxelizer = "single_pass", const std::string& backend = "cpu", int device = 0);

#endif
