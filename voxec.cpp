// @todo erode for angle slabs

#include "voxec.h"
#include "progress.h"
#include "json_logger.h"

#include <random>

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
		m.insert(std::make_pair(std::string("traverse"), &instantiate<op_traverse<chunked_voxel_storage>>));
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
