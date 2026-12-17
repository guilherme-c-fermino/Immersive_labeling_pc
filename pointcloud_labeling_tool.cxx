#include <cgv/base/base.h>
#include "pointcloud_labeling_tool.h"
#include <cgv_gl/gl/gl.h>
#include <cgv/gui/file_dialog.h>
#include <cgv/gui/trigger.h>
#include <cgv/math/ftransform.h>
#include <cgv/math/constants.h>
#include <cgv/math/pose.h>
#include <cgv/utils/dir.h>

#include <cgv/base/import.h>
#include <cgv/defines/quote.h>
#include <cgv/base/find_action.h>
#include <cgv/signal/signal.h>
#include <cgv/utils/file.h>

#include <algorithm>
#include <random>
#include <chrono>
#include <numeric>
#include <cstdio>
#include <cmath>
#include <queue>
#include <concurrency.h>
#include "util.h"

#ifdef _WIN32
// declared by hand so windows.h (and its min/max macros) stays out of this file
extern "C" __declspec(dllimport) unsigned long __stdcall mciSendStringA(const char*, char*, unsigned int, struct HWND__*);
#pragma comment(lib, "winmm.lib")
#endif

using namespace std;
using namespace cgv::base;
using namespace cgv::signal;
using namespace cgv::type;
using namespace cgv::gui;
using namespace cgv::data;
using namespace cgv::utils;
using namespace cgv::render;
using namespace cgv::pointcloud;
using namespace vrui;

using namespace pct;

namespace {	

	//functions and data

	static cgv::pointcloud::utility::WorkerPool pool(std::thread::hardware_concurrency() - 1);
	
	//glCheckError from https://learnopengl.com/In-Practice/Debugging
	GLenum glCheckError_(const char* file, int line)
	{
		GLenum errorCode;
		while ((errorCode = glGetError()) != GL_NO_ERROR)
		{
			std::string error;
			switch (errorCode)
			{
			case GL_INVALID_ENUM:                  error = "INVALID_ENUM"; break;
			case GL_INVALID_VALUE:                 error = "INVALID_VALUE"; break;
			case GL_INVALID_OPERATION:             error = "INVALID_OPERATION"; break;
			case GL_STACK_OVERFLOW:                error = "STACK_OVERFLOW"; break;
			case GL_STACK_UNDERFLOW:               error = "STACK_UNDERFLOW"; break;
			case GL_OUT_OF_MEMORY:                 error = "OUT_OF_MEMORY"; break;
			case GL_INVALID_FRAMEBUFFER_OPERATION: error = "INVALID_FRAMEBUFFER_OPERATION"; break;
			}
			std::cout << error << " | " << file << " (" << line << ")" << std::endl;
		}
		return errorCode;
	}
	#define glCheckError() glCheckError_(__FILE__, __LINE__)

	//prints errors in debug builds if shader code is wrong
	void shaderCheckError(cgv::render::shader_program& prog, const char name[]) {
#ifndef NDEBUG
		if (prog.last_error.size() > 0) {
			std::cerr << "error in " << name << "\n" << prog.last_error << '\n';
			prog.last_error = "";
		}
#endif // #ifdef NDEBUG
	}

	std::array<bool, NUM_OF_INTERACTIONS> interaction_mode_help_text_default_visibility = {true,true,true,true,true};

	inline bool is_labeling_mode(int mode) {
		return mode == (int)InteractionMode::LABELING || mode == (int)InteractionMode::LABELING_2 || mode == (int)InteractionMode::LABELING_3;
	}

	void tesselate_ray(const int edges, const float length, const float radius, std::vector<cgv::math::fvec<float, 3>>& container) {

		for (int e = 0; e <= edges; ++e) {
			float angle = (2.f * PI * e) / edges;
			float y = radius * std::sin(angle);
			float z = radius * std::cos(angle);
			container.emplace_back(0.f, y, z);
			container.emplace_back(length, y, z);
		}
	}
}
// methods

///
pointcloud_labeling_tool::pointcloud_labeling_tool() : palette_clipboard_record_id(-1){
	set_name("pointcloud_cleaning_tool");
	
	point_server_ptr = nullptr;

	file_contains_label_groups = false;

	//initialize custom control providers
	labeled_point_group_control = pct::bitfield_control_provider<GLint>(~(~0u << 32) & (~0u << 16), &visible_point_groups);
	default_point_group_control = pct::bitfield_control_provider<GLint>((GLint)point_label_group::VISIBLE, &visible_point_groups);
	selected_point_group_control = pct::bitfield_control_provider<GLint>((GLint)point_label_group::SELECTED_BIT, &visible_point_groups);

	clipboard_ptr = std::make_shared<point_cloud_clipboard>();
	cgv::pointcloud::ref_octree_lod_generator<pct::indexed_point>(1); // initialize and/or increment ref count of lod generator singelton
	
	//add a record for the label palette
	std::unique_ptr<point_cloud_record> rec = std::make_unique<point_cloud_record>();

	point_cloud_registration = point_cloud_registration_tool(clipboard_ptr);
	clipboard_ptr->register_event_listener(&point_cloud_registration);

	writing_thread = nullptr;
	skip_frustum_culling = false;
	chunks_disabled = false;

	point_surface_style = surface_render_style();

	source_point_cloud.ref_render_style().draw_circles = true;
	
	max_points = 1000000;
	extended_frustum_size = 1.67;

	draw_teleport_destination = false;
	show_teleport_ray = true;
	teleport_spere_radius_factor = 0.04;
	teleport_ray_radius = 0.015;

	srs.radius = 0.12f;
	ars.length_scale = 0.05f;

	rcrs.radius = 0.003f;
	rcrs.rounded_caps = true;

	tablet_cursor_style.show_caps = true;
	tablet_cursor_style.rounded_caps = false;

	visible_point_groups = (GLint)point_label_group::VISIBLE;

	cube_length = 0.05f;
	cube_rhand = box3(vec3(-cube_length, cube_length, cube_length), vec3(cube_length, cube_length, cube_length));
	//plane_length = 0.05f;
	plane_box_rhand = box3(vec3(-0.001f, -0.1f, -0.1f), vec3(0.001f, 0.1f, 0.1f));

	interaction_mode = InteractionMode::TELEPORT;

	world.build_scene(5, 7, 3, 0.2f, 1.6f, 0.8f, table_height, 0.03f);

	//reflected members
	radius_for_test_labeling = 1.4;

	color_based_on_lod = false;
	
	pointcloud_fit_table = true;

	clear_selection_labels_after_copy = true;

	// model positioning 
	concat_mat.identity();
	is_scaling = false;
	is_rotating_moving = false;
	is_tp_floor = false;

	//load mesh
	show_surface = false;
	cull_mode = CM_BACKFACE;
	color_mapping = cgv::render::CM_COLOR;
	surface_color = rgb(0.7f, 0.2f, 1.0f);
	illumination_mode = IM_ONE_SIDED;

	show_wireframe = false;

	show_vertices = false;

	for (int i =0;i<2;++i){
		controller_poses[i] = mat34(0);
	}
	// set up point selection group filters, enable labeling of point in any group except protected 
	default_point_selection_group_mask = point_selection_group_mask = (int)point_label_group::GROUP_MASK & ~(int)point_label_group::PROTECTED_BIT;
	default_point_selection_exclude_group_mask = point_selection_exclude_group_mask = (int)point_label_group::PROTECTED_BIT; //exclude

	//create label history with a fixed size of (2^24)-1 points
	history_ptr = new history(24);

	default_point_selection_color = point_selection_color = rgba(0.09, 0.7, 1.0, 1.0);
	// offset in minus Z axis -0.1f
	initial_offset_rhand = vec3(0, 0, -0.1f);
	curr_offset_rhand = initial_offset_rhand;
	hand_offset[0] = hand_offset[1] = initial_offset_rhand;
	
	build_palette();
	
	picked_sphere_index = 0;
	picked_label = (int32_t)point_label_group::DELETED;
	picked_semantic_id = 0;
	picked_label_operation = point_label_operation::REPLACE;
	point_selection_shape = selection_shape::SS_SPHERE;
	point_pushing_shape = selection_shape::SS_CUBOID;
	point_editing_tool = pallete_tool::PT_BRUSH;

	// Instance labeling defaults
	instance_counter = 1;
	instance_multiplier = 1000;

	sphere_style_rhand.radius = 0.02f;
	sphere_style_lhand.radius = 0.02f;
	radius_adjust_step = 0.001f;
	//create a blacklist for shapes not avaiable as push tool
	pushing_shape_blacklist.insert(selection_shape::SS_PLANE);
	pushing_shape_blacklist.insert(selection_shape::SS_ALL);

	selection_shape_blacklist.insert(selection_shape::SS_ALL);

	//help text labels
	li_help[0] = li_help[1] = -1;
	box_is_active_labeling_variant = -1;
	paste_mode_controller_label_variant_index = -1;
	
	share_reduction_pass = false;

	use_vr_kit_as_pivot = false;
	
	plane_invert_selection = false;		

	sliding_window_size = 100;
	draw_time = stats::scalar_sliding_window<GLuint64>(sliding_window_size);

	connect(get_animation_trigger().shoot, this, &pointcloud_labeling_tool::timer_event);
	
	reduce_time_cpu = stats::scalar_sliding_window<double>(sliding_window_size);
	reduce_time_gpu = stats::scalar_sliding_window<double>(sliding_window_size);
	
	labeling_time_cpu = stats::scalar_sliding_window<double>(sliding_window_size);
	labeling_time_gpu = stats::scalar_sliding_window<double>(sliding_window_size);
	//poll_reduce_timer and poll_query_data are initialized as false
	poll_reduce_timer_data = poll_query_data = false;

	paste_pointcloud_follow_controller = false;
	palette_clipboard_point_cloud_id = -1;

	static const std::unordered_map<unsigned, std::string> name_map;
	static const std::unordered_map<unsigned, rgba> color_map;
	set_palette_label_color_map(color_map);
	set_palette_label_text_map(name_map);

	//initialize tool label arrays
	for (auto& a : tool_help_label_id)
		for (auto& e : a)
			e = -1;
	for (auto& a : tool_help_label_allways_drawn)
		for (auto& e : a)
			e = false;

	box_shaped_selection_is_constraint = false;

	use_autopilot = false;
	navigation_is_controller_path = false;
	navigation_selected_controller = 1;
	start_l = false;

	log_fps = false;
	log_labeling_gpu_time = false;
	log_labeling_cpu_time = false;
	log_reduce_time = false;
	log_reduce_cpu_time = false;
	log_draw_time = false;

	tra_hmd = false;
	is_show_tra = false;
	adapt_clod = false;
}

pointcloud_labeling_tool::~pointcloud_labeling_tool()
{
	cgv::pointcloud::ref_octree_lod_generator<pct::indexed_point>(-1);
}

///
namespace {

	struct point_label_brush {
		uint32_t label;
		point_label_operation operation;
		selection_shape shape;
		
		uint32_t point_groups;
		uint32_t excluded_point_groups;
		bool group_override;

		constexpr point_label_brush() : label(0), operation(point_label_operation::NONE), shape(selection_shape::SS_NONE),
			point_groups((uint32_t)point_label_group::GROUP_MASK), excluded_point_groups(0), group_override(false){}

		constexpr point_label_brush(const uint32_t l, const point_label_operation op, const selection_shape sh) : label(l), operation(op), shape(sh),
			point_groups((uint32_t)point_label_group::GROUP_MASK), excluded_point_groups(0), group_override(false){}
	
		void set_group_override(uint32_t groups, uint32_t excluded_groups) {
			point_groups = groups;
			excluded_point_groups = excluded_groups;
			group_override = true;
		}
	};
}
///
bool pointcloud_labeling_tool::self_reflect(cgv::reflect::reflection_handler & rh)
{
	return
		rh.reflect_member("pointcloud_fit_table", pointcloud_fit_table) &&
		rh.reflect_member("max_points", max_points) &&
		rh.reflect_member("point_color_based_on_lod", color_based_on_lod) &&
		rh.reflect_member("model_scale", source_point_cloud.ref_point_cloud_scale()) &&
		rh.reflect_member("model_position_x", source_point_cloud.ref_point_cloud_position().x()) &&
		rh.reflect_member("model_position_y", source_point_cloud.ref_point_cloud_position().y()) &&
		rh.reflect_member("model_position_z", source_point_cloud.ref_point_cloud_position().z()) &&
		rh.reflect_member("model_rotation_x", source_point_cloud.ref_point_cloud_rotation().x()) &&
		rh.reflect_member("model_rotation_y", source_point_cloud.ref_point_cloud_rotation().y()) &&
		rh.reflect_member("model_rotation_z", source_point_cloud.ref_point_cloud_rotation().z()) &&
		rh.reflect_member("show_environment", world.show_environment) &&
		rh.reflect_member("show_table", world.show_table) &&
		rh.reflect_member("show_controller_button_labels", show_controller_labels) &&
		rh.reflect_member("show_left_bar", show_left_bar) &&
		rh.reflect_member("show_help_always_visible", always_show_help) &&
		rh.reflect_member("clod_point_style", source_point_cloud.ref_render_style()) &&
		rh.reflect_member("chunk_size", preparation_settings.chunk_cube_size) &&
		rh.reflect_member("label_palette_file", label_palette_file) &&
		rh.reflect_member("interaction_mode", interaction_mode) &&
		rh.reflect_member("skip_frustum_culling", skip_frustum_culling) &&
		rh.reflect_member("use_chunks_for_labeling", point_cloud_interaction_settings.use_chunks) &&
		rh.reflect_member("enable_performance_stats", enable_performance_stats) &&
		rh.reflect_member("sliding_window_size", sliding_window_size) &&
		rh.reflect_member("disable_main_view", disable_main_view) &&
		rh.reflect_member("allow_point_deduplication", preparation_settings.allow_point_deduplication) &&
		rh.reflect_member("extended_frustum_size", extended_frustum_size) &&
		rh.reflect_member("point_editing_tool", point_editing_tool) &&
		rh.reflect_member("show_teleport_ray", show_teleport_ray) &&
		rh.reflect_member("visible_groups", visible_point_groups) &&
		rh.reflect_member("clear_selection_labels_after_copy", clear_selection_labels_after_copy) &&
		rh.reflect_member("instance_multiplier", instance_multiplier);
}
///
void pointcloud_labeling_tool::on_set(void * member_ptr)
{
	if (member_ptr == &world.show_environment || member_ptr == &world.show_table || member_ptr == &world.show_floor) {
		world.clear_scene();
		world.build_scene(5, 7, 3, 0.2f, 1.6f, 0.8f, table_height, 0.03f);
	}
	else if (member_ptr == &label_palette_file) {
		if (!label_palette_file.empty()) {
			auto fn = cgv::base::find_data_file(label_palette_file, "MD", QUOTE_SYMBOL_VALUE(INPUT_DIR)); //makro suffers from namespace pollution from math/constants-h if path starts with e.g. E:
			if (fn.size() > 0)
				load_labels_from(fn);
			else
				load_labels_from(label_palette_file);
		}
	}
	else if ((intptr_t)member_ptr >= (intptr_t)(&source_point_cloud.ref_point_cloud_position().x()) && (intptr_t)member_ptr <= (intptr_t)(&source_point_cloud.ref_point_cloud_position().z()))
	{
		point_server_ptr->ref_point_cloud_position() = source_point_cloud.ref_point_cloud_position();
	}
	else if ((intptr_t)member_ptr >= (intptr_t)(&source_point_cloud.ref_point_cloud_rotation().x()) && (intptr_t)member_ptr <= (intptr_t)(&source_point_cloud.ref_point_cloud_rotation().z()))
	{
		point_server_ptr->ref_point_cloud_rotation() = source_point_cloud.ref_point_cloud_rotation();
	}
	else if (member_ptr == &source_point_cloud.ref_point_cloud_scale())
	{
		point_server_ptr->ref_point_cloud_scale() = source_point_cloud.ref_point_cloud_scale();
	}
	else if (member_ptr == &sliding_window_size) {
		draw_time.resize(sliding_window_size);
		reduce_time_cpu.resize(sliding_window_size);
		reduce_time_gpu.resize(sliding_window_size);
	}
	else if (member_ptr == &palette_position) {
		apply_palette_layout();
		// the frozen anchor belongs to the previous mode, so re-capture it in the new one
		if (palette_lock_side_panels)
			apply_palette_lock();
		refresh_dynamic_button_icons();
	}
	else if (member_ptr == &palette_head_distance ||
		member_ptr == &palette_head_height || member_ptr == &palette_panel_angle_deg ||
		member_ptr == &palette_toggle_drop || member_ptr == &palette_toggle_pull ||
		member_ptr == &palette_toggle_row_scale ||
		member_ptr == &palette_toggle_col_scale ||
		member_ptr == &palette_button_tilt ||
		member_ptr == &palette_split_panels) {
		apply_palette_layout();
	}
	else if (member_ptr == &palette_show_colour_panel) {
		refresh_palette_panel_visibility();
	}
	else if (member_ptr == &palette_show_function_panel) {
		refresh_palette_panel_visibility();
	}
	else if (member_ptr == &palette_lock_side_panels) {
		apply_palette_lock();
	}
	else if (member_ptr == &interaction_mode) {
		update_interaction_mode((InteractionMode)interaction_mode);
	}
	else if (member_ptr == &max_points) {
		if (max_points <= 0)
			max_points = 1;
		for (auto& e : reduction_state)
			e.resize(max_points);
	}
	else if (member_ptr == &disable_main_view) {
		//free some memory if disabled
		if (disable_main_view) {
			for (auto& s : reduction_state)
				s.clear(*this->get_context());
			reduction_state.clear();
		}
	}
	else if (member_ptr == &enable_performance_stats) {
		point_server_ptr->configure_timers(enable_performance_stats, enable_performance_stats);
	}
	update_member(member_ptr);
	post_redraw();
}
///
void pointcloud_labeling_tool::on_register()
{
	if (point_cloud_registration.get_provider() == nullptr) {
		cgv::base::node* node_ptr = const_cast<cgv::base::node*>(dynamic_cast<const cgv::base::node*>(this));
		point_cloud_providers.clear();
		cgv::base::find_interface<cgv::pointcloud::point_cloud_provider>(cgv::base::base_ptr(node_ptr), point_cloud_providers);
		if (point_cloud_providers.size() > 0)
			point_cloud_registration.set_provider(point_cloud_providers[0]);
	}
}
///
void pointcloud_labeling_tool::unregister()
{
	if (point_cloud_registration.get_provider()) {
		cgv::base::node* node_ptr = const_cast<cgv::base::node*>(dynamic_cast<const cgv::base::node*>(this));
		point_cloud_providers.clear();
		cgv::base::find_interface<cgv::pointcloud::point_cloud_provider>(cgv::base::base_ptr(node_ptr), point_cloud_providers);
		if (point_cloud_providers.size() == 0)
			point_cloud_registration.set_provider(nullptr);
	}
}
///
bool pointcloud_labeling_tool::init(cgv::render::context& ctx)
{
	//glDisable(GL_DEBUG_OUTPUT);
	cgv::gui::connect_vr_server(true);

	glGenQueries(2, gl_render_query);
	glGenQueries(2, reduce_timer_query);
	poll_query_data = false;

	cgv::render::view* view_ptr = find_view_as_node();

	if (view_ptr) {
		view_ptr->set_view_up_dir(vec3(0, 1, 0));
		view_ptr->set_focus(vec3(0, 0, 0));
		//view_ptr->set_eye_keep_view_angle(dvec3(0, 4, -4));
		// if the view points to a vr_view_interactor
		vr_view_ptr = dynamic_cast<vr_view_interactor*>(view_ptr);
		if (vr_view_ptr) {
			// configure vr event processing
			vr_view_ptr->set_event_type_flags(
				cgv::gui::VREventTypeFlags(
					cgv::gui::VRE_KEY +
					cgv::gui::VRE_ONE_AXIS +
					cgv::gui::VRE_TWO_AXES +
					cgv::gui::VRE_TWO_AXES_GENERATES_DPAD +
					cgv::gui::VRE_POSE
				));
			vr_view_ptr->enable_vr_event_debugging(false);
			// configure vr rendering
			vr_view_ptr->draw_action_zone(false);
			vr_view_ptr->draw_vr_kits(true);
			vr_view_ptr->enable_blit_vr_views(true);
			vr_view_ptr->set_blit_vr_view_width(200);
		}
	}

	cgv::render::ref_cone_renderer(ctx, 1);
	cgv::render::ref_box_renderer(ctx, 1);
	cgv::render::ref_clod_point_renderer(ctx, 1);
	cgv::render::ref_sphere_renderer(ctx, 1);
	cgv::render::ref_arrow_renderer(ctx, 1);
	cgv::render::ref_box_wire_renderer(ctx, 1);
	cgv::render::ref_point_renderer(ctx, 1);

	// share history with point server
	point_server_ptr = &ref_point_cloud_server(ctx, 1);
	std::unique_ptr<history> history_uptr(history_ptr, std::default_delete<history>());
	point_server_ptr->swap_history(history_uptr);

	palette.init(ctx);
	//rgbd_input_palette.init(ctx);

	// open the sounds up front so the first click does not stall on decoding
	for (const char* snd : { "BUTT_CLICK.mp3", "BUTT_ERROR.mp3" })
		sound_alias(snd);

	//ctx.set_bg_color(0.7, 0.7, 0.8, 1.0);
	ctx.set_bg_color(1.0, 1.0, 1.0, 1.0);

	//add label color lookup table buffer, begin copy after the first element which stands for the color of the delete label
	glCreateBuffers(1, &color_map_buffer);
	glNamedBufferData(color_map_buffer, (PALETTE_COLOR_MAPPING.size() - 1) * sizeof(vec4), PALETTE_COLOR_MAPPING.data() + 1, GL_STATIC_READ);
	color_map_buffer_size = (GLuint)(PALETTE_COLOR_MAPPING.size() - 1);

	// create shader prog for selectiv labeling based on existing labels
	if (!selection_relabel_prog.is_created()) {
		selection_relabel_prog.create(ctx);
		selection_relabel_prog.attach_file(ctx, "selection_labeler.glcs", cgv::render::ST_COMPUTE);
		shaderCheckError(selection_relabel_prog, "selection_labeler.glcs");
		selection_relabel_prog.attach_file(ctx, "point_label.glsl", cgv::render::ST_COMPUTE);
		shaderCheckError(selection_relabel_prog, "point_label.glsl");
		selection_relabel_prog.attach_file(ctx, "point_label_history.glsl", cgv::render::ST_COMPUTE);
		shaderCheckError(selection_relabel_prog, "point_label_history.glsl");
		selection_relabel_prog.link(ctx, true);
	}
	// create shader prog for rollback
	if (!label_rollback_prog.is_created()) {
		label_rollback_prog.create(ctx);
		label_rollback_prog.attach_file(ctx, "point_label_rollback.glcs", cgv::render::ST_COMPUTE);
		shaderCheckError(label_rollback_prog, "point_label_rollback.glcs");
		label_rollback_prog.attach_file(ctx, "point_label.glsl", cgv::render::ST_COMPUTE);
		label_rollback_prog.attach_file(ctx, "point_label_history.glsl", cgv::render::ST_COMPUTE);
		label_rollback_prog.link(ctx, true);
		history_ptr->set_rollback_shader_prog(&label_rollback_prog);
	}

	//initialize label shaders
	ref_label_shader_manager(ctx, 1);

	//initialize label buffer
	glCreateBuffers(1, &lod_to_color_lut_buffer);


	//initialize paste buffer
	glCreateBuffers(1, &clipboard_paste_point_buffer);
	glCreateBuffers(1, &clipboard_paste_reduce_ids);
	//initialize rollback feature
	history_ptr->init(ctx);
	//initialize text field
	text_labels.set_vr_view(vr_view_ptr);
	text_labels.init(ctx);

	//initialize controller text fields
	controller_labels[0].set_vr_view(vr_view_ptr);
	controller_labels[1].set_vr_view(vr_view_ptr);
	controller_labels[0].init(ctx);
	controller_labels[1].init(ctx);

	//initialize palettes
	palette.init_text_labels(ctx, vr_view_ptr);
	//rgbd_input_palette.init_text_labels(ctx, vr_view_ptr);

	//add labels for controllers

	tool_help_label_id.fill(std::array<uint32_t, 2>{ (uint32_t)-1, (uint32_t)-1});
	const rgba tool_label_color = rgba(0.8f, 0.4f, 0.4f, 1.0f);
	vec3 tool_help_label_offset = vec3(0.06, 0.0, 0.0125);
	right_tool_label_offset = tool_help_label_offset;
	left_tool_label_offset = vec3(-0.06, 0.0, 0.0125);
	tool_label_scale = 0.2f;
	tool_label_ori = quat(vec3(1, 0, 0), -1.5f);
	CoordinateSystem tool_help_label_coordinate_system = CS_RIGHT_CONTROLLER;
	CoordinateSystem status_label_coordinate_system = CS_LEFT_CONTROLLER;
	controller_labels[0].set_coordinate_system(CoordinateSystem::CS_LEFT_CONTROLLER);
	controller_labels[1].set_coordinate_system(CoordinateSystem::CS_RIGHT_CONTROLLER);
	controller_label_color = rgba(0.1, 0.2, 0.93, 1.0);

	
	{	//defaults for trackpad up/down
		int label_right_track_pad_up = controller_labels[1].add_variant(CLP_TRACKPAD_UP, "forward", controller_label_color);
		int label_right_track_pad_down = controller_labels[1].add_variant(CLP_TRACKPAD_DOWN, "backward", controller_label_color);

		int label_left_track_pad_up = controller_labels[0].add_variant(CLP_TRACKPAD_UP, "next interaction", controller_label_color);
		int label_left_track_pad_down = controller_labels[0].add_variant(CLP_TRACKPAD_DOWN, "prev. interaction", controller_label_color);
		// in the labeling modes the left stick moves the viewer like the right one
		int label_left_move_up = controller_labels[0].add_variant(CLP_TRACKPAD_UP, "forward", controller_label_color);
		int label_left_move_down = controller_labels[0].add_variant(CLP_TRACKPAD_DOWN, "backward", controller_label_color);

		for (int i = 0; i < InteractionMode::NUM_OF_INTERACTIONS; ++i) {
			const bool labeling = i == InteractionMode::LABELING || i == InteractionMode::LABELING_2 || i == InteractionMode::LABELING_3;
			controller_label_variants[1][i][CLP_TRACKPAD_UP].push_back(label_right_track_pad_up);
			controller_label_variants[1][i][CLP_TRACKPAD_DOWN].push_back(label_right_track_pad_down);
			controller_label_variants[0][i][CLP_TRACKPAD_UP].push_back(labeling ? label_left_move_up : label_left_track_pad_up);
			controller_label_variants[0][i][CLP_TRACKPAD_DOWN].push_back(labeling ? label_left_move_down : label_left_track_pad_down);
		}
	}

	{
		config_help_label_id = text_labels.add_label(
				"[Config]\n"
				"Adjust the size of points and CLOD factor\n"
				"Stick <Horizontal> [Left Ctrl]: adjust point size\n"
				"Stick <Horizontal> [Right Ctrl]: adjust CLOD factor\n"
				"Grip [Right Ctrl]: toggle point spacing probe\n"
				"B button [Right Ctrl]: apply measured spacing\n",
				tool_label_color);
		tool_help_label_id[InteractionMode::CONFIG][1] = config_help_label_id;
		text_labels.place_label(config_help_label_id,
			tool_help_label_offset, tool_label_ori, tool_help_label_coordinate_system, LA_LEFT, tool_label_scale);
		text_labels.hide_label(config_help_label_id);
	}
	controller_label_variants[1][InteractionMode::CONFIG][CLP_GRIP].push_back(
		controller_labels[1].add_variant(CLP_GRIP, "toggle\npoint spacing\nprobe", controller_label_color));
	controller_label_variants[1][InteractionMode::CONFIG][CLP_SIDE].push_back(
		controller_labels[1].add_variant(CLP_SIDE, "apply\nspacing", controller_label_color));
	
	{
		clod_parameters_template_str =
			"Trackpad:\n"
			"Stick <Vertical> [Left Ctrl]: change mode\n"
			"====================================\n"
			"CLOD Factor: %f\n"
			"Scale: %f\n"
			"Point Spacing (L0): %f m\n"
			"Point Size:    %f\n"
			"min. Millimeters: %f mm\n";
		std::array<char, 512> buff;
		auto& style = source_point_cloud.ref_render_style();
		std::snprintf(buff.data(), buff.size(), clod_parameters_template_str.data(), style.CLOD, style.scale, style.spacing, style.pointSize, style.min_millimeters);
		clod_parameters_label_id = text_labels.add_label(
			std::string(buff.data()),
			tool_label_color);

		tool_help_label_id[InteractionMode::CONFIG][0] = clod_parameters_label_id;
		
		text_labels.place_label(clod_parameters_label_id,
			left_tool_label_offset, tool_label_ori, status_label_coordinate_system, LA_RIGHT, tool_label_scale);
		text_labels.hide_label(clod_parameters_label_id);
	}

	{
		tool_help_label_id[InteractionMode::LABELING][1] =
			text_labels.add_label(
				"[Painter Labeling]\n"
				"Stick <Vertical> [Left Ctrl]: change mode\n"
				"Stick <Horizontal> [Left Ctrl]: change brush shape\n"
				"Trigger [Left Ctrl]: toggle inpaint/outpaint\n"
				"Grip [Left Ctrl]: grab point cloud\n"
				"Both Grips: scale cloud (spread hands = bigger)\n"
				"Trigger [Right Ctrl] at a menu: press button\n"
				"Y button [Left Ctrl]: undo last committed painting\n"
				"X button [Left Ctrl]: toggle instance colors\n"
				"Trigger [Right Ctrl]: paint label on points\n"
				"Stick <Vertical> [Right Ctrl]: move forward/back\n"
				"Stick <Horizontal> [Right Ctrl]: brush size (left +, right -)\n"
				"Stick Click [Right Ctrl]: commit painting (instance++)\n"
				"Stick Click [Left Ctrl]: cancel painting\n"
				"Grip [Right Ctrl]: invert plane / grab\n"
				"B button [Right Ctrl]: instance++\n"
				"A button [Right Ctrl]: instance--\n",
				tool_label_color);

		auto li = tool_help_label_id[InteractionMode::LABELING][1];
		text_labels.place_label(li,
			tool_help_label_offset, tool_label_ori, tool_help_label_coordinate_system, LA_LEFT, tool_label_scale);
		text_labels.hide_label(li);

		controller_label_variants[1][InteractionMode::LABELING][CLP_TRACKPAD_RIGHT].push_back(
			controller_labels[1].add_variant(CLP_TRACKPAD_RIGHT, "size -", controller_label_color));

		box_is_constraint_label_variant = controller_labels[1].add_variant(CLP_TRACKPAD_RIGHT, "constraint", controller_label_color);

		paste_is_shown = controller_labels[1].add_variant(CLP_TRACKPAD_RIGHT, "paste", controller_label_color);

		controller_label_variants[1][InteractionMode::LABELING][CLP_TRACKPAD_LEFT].push_back(
			controller_labels[1].add_variant(CLP_TRACKPAD_LEFT, "+ size", controller_label_color));
		clear_box_label_variant = controller_labels[1].add_variant(CLP_TRACKPAD_LEFT, "clear box", controller_label_color);

		// reserve some space for each pickable shape + paste mode
		controller_label_variants[1][InteractionMode::LABELING][CLP_GRIP].resize(selection_shape::NUM_OF_SHAPES + 1, -1);

		// set grip button texts
		int label_move_right_controller = controller_labels[1].add_variant(CLP_GRIP, "grab", controller_label_color);
		for (int v = 0; v < controller_label_variants[1][InteractionMode::LABELING][CLP_GRIP].size(); ++v)
			controller_label_variants[1][InteractionMode::LABELING][CLP_GRIP][v] = label_move_right_controller;

		controller_label_variants[1][InteractionMode::LABELING][CLP_GRIP][selection_shape::SS_PLANE] =
			controller_labels[1].add_variant(CLP_GRIP, "invert", controller_label_color);
		//paste_mode_controller_label_variant_index = selection_shape::NUM_OF_SHAPES;
		//controller_label_variants[1][InteractionMode::LABELING][CLP_GRIP][paste_mode_controller_label_variant_index] =
			//controller_labels[1].add_variant(CLP_GRIP, "paste", controller_label_color);
		controller_label_variants[0][InteractionMode::LABELING][CLP_GRIP].push_back(
			controller_labels[0].add_variant(CLP_GRIP, "grab\n(both: scale)", controller_label_color));

		controller_label_variants[1][InteractionMode::LABELING][CLP_MENU_BUTTON].push_back(
			controller_labels[1].add_variant(CLP_MENU_BUTTON, "instance++", controller_label_color));
		box_is_active_labeling_variant = controller_labels[1].add_variant(CLP_MENU_BUTTON, "set label", controller_label_color);
		controller_label_variants[0][InteractionMode::LABELING][CLP_MENU_BUTTON].push_back(
			controller_labels[0].add_variant(CLP_MENU_BUTTON, "undo", controller_label_color));
		controller_label_variants[1][InteractionMode::LABELING][CLP_SIDE].push_back(
			controller_labels[1].add_variant(CLP_SIDE, "instance--", controller_label_color));
		controller_label_variants[0][InteractionMode::LABELING][CLP_SIDE].push_back(
			controller_labels[0].add_variant(CLP_SIDE, "instance\ncolors", controller_label_color));

		// Trigger labels for LABELING mode
		controller_label_variants[1][InteractionMode::LABELING][CLP_TRIGGER].push_back(
			controller_labels[1].add_variant(CLP_TRIGGER, "paint", controller_label_color));
		controller_label_variants[0][InteractionMode::LABELING][CLP_TRIGGER].push_back(
			controller_labels[0].add_variant(CLP_TRIGGER, "paint", controller_label_color));

		// Shape labels for left controller stick horizontal
		controller_label_variants[0][InteractionMode::LABELING][CLP_TRACKPAD_LEFT].push_back(
			controller_labels[0].add_variant(CLP_TRACKPAD_LEFT, "<-shape", controller_label_color));
		controller_label_variants[0][InteractionMode::LABELING][CLP_TRACKPAD_RIGHT].push_back(
			controller_labels[0].add_variant(CLP_TRACKPAD_RIGHT, "shape->", controller_label_color));

		// Stick click: right=instance++, left=instance-- (mirrors B/A buttons for consistency)
		controller_label_variants[1][InteractionMode::LABELING][CLP_TRACKPAD_CENTER].push_back(
			controller_labels[1].add_variant(CLP_TRACKPAD_CENTER, "confirm", rgba(0.2f, 0.9f, 0.2f, 1.0f)));
		controller_label_variants[0][InteractionMode::LABELING][CLP_TRACKPAD_CENTER].push_back(
			controller_labels[0].add_variant(CLP_TRACKPAD_CENTER, "cancel", rgba(0.9f, 0.2f, 0.2f, 1.0f)));
	}

	{
		tool_help_label_id[InteractionMode::LABELING_2][1] =
			text_labels.add_label(
				"[Sculpt Labeling]\n"
				"Sculpt to isolate, label apply after confirm!\n"
				"Trigger [Left Ctrl]: toggle outcrop/incrop\n"
				"Stick <Vertical> [Left Ctrl]: change mode\n"
				"Stick <Horizontal> [Left Ctrl]: change chisel shape\n"
				"Stick Click [Left Ctrl]: cancel sculpt\n"
				"Grip [Left Ctrl]: grab point cloud\n"
				"Both Grips: scale cloud (spread hands = bigger)\n"
				"Trigger [Right Ctrl] at a menu: press button\n"
				"Y button [Left Ctrl]: undo last label\n"
				"X button [Left Ctrl]: toggle instance colors\n"
				"Trigger [Right Ctrl]: sculpt (hide points)\n"
				"Stick <Vertical> [Right Ctrl]: move forward/back\n"
				"Stick <Horizontal> [Right Ctrl]: chisel size (left +, right -)\n"
				"Stick Click [Right Ctrl]: confirm label\n"
				"Grip [Right Ctrl]: invert plane / grab\n"
				"B button [Right Ctrl]: instance++\n"
				"A button [Right Ctrl]: instance--\n",
				tool_label_color);

		auto li = tool_help_label_id[InteractionMode::LABELING_2][1];
		text_labels.place_label(li,
			tool_help_label_offset, tool_label_ori, tool_help_label_coordinate_system, LA_LEFT, tool_label_scale);
		text_labels.hide_label(li);

		controller_label_variants[1][InteractionMode::LABELING_2][CLP_TRACKPAD_RIGHT].push_back(
			controller_labels[1].add_variant(CLP_TRACKPAD_RIGHT, "size -", controller_label_color));

		controller_label_variants[1][InteractionMode::LABELING_2][CLP_TRACKPAD_LEFT].push_back(
			controller_labels[1].add_variant(CLP_TRACKPAD_LEFT, "+ size", controller_label_color));

		// reserve some space for each pickable shape + paste mode
		controller_label_variants[1][InteractionMode::LABELING_2][CLP_GRIP].resize(selection_shape::NUM_OF_SHAPES + 1, -1);

		// set grip button texts
		int label_move_right_controller_2 = controller_labels[1].add_variant(CLP_GRIP, "grab", controller_label_color);
		for (int v = 0; v < controller_label_variants[1][InteractionMode::LABELING_2][CLP_GRIP].size(); ++v)
			controller_label_variants[1][InteractionMode::LABELING_2][CLP_GRIP][v] = label_move_right_controller_2;

		controller_label_variants[1][InteractionMode::LABELING_2][CLP_GRIP][selection_shape::SS_PLANE] =
			controller_labels[1].add_variant(CLP_GRIP, "invert", controller_label_color);

		controller_label_variants[0][InteractionMode::LABELING_2][CLP_GRIP].push_back(
			controller_labels[0].add_variant(CLP_GRIP, "grab\n(both: scale)", controller_label_color));

		controller_label_variants[1][InteractionMode::LABELING_2][CLP_MENU_BUTTON].push_back(
			controller_labels[1].add_variant(CLP_MENU_BUTTON, "instance++", controller_label_color));
		controller_label_variants[0][InteractionMode::LABELING_2][CLP_MENU_BUTTON].push_back(
			controller_labels[0].add_variant(CLP_MENU_BUTTON, "undo", controller_label_color));
		controller_label_variants[1][InteractionMode::LABELING_2][CLP_SIDE].push_back(
			controller_labels[1].add_variant(CLP_SIDE, "instance--", controller_label_color));
		controller_label_variants[0][InteractionMode::LABELING_2][CLP_SIDE].push_back(
			controller_labels[0].add_variant(CLP_SIDE, "instance\ncolors", controller_label_color));

		// Stick click labels: cancel (left, red) and confirm (right, green)
		controller_label_variants[0][InteractionMode::LABELING_2][CLP_TRACKPAD_CENTER].push_back(
			controller_labels[0].add_variant(CLP_TRACKPAD_CENTER, "cancel", rgba(0.9f, 0.2f, 0.2f, 1.0f)));
		controller_label_variants[1][InteractionMode::LABELING_2][CLP_TRACKPAD_CENTER].push_back(
			controller_labels[1].add_variant(CLP_TRACKPAD_CENTER, "confirm", rgba(0.2f, 0.9f, 0.2f, 1.0f)));

		// Trigger labels for LABELING_2 (sculpt) mode
		controller_label_variants[1][InteractionMode::LABELING_2][CLP_TRIGGER].push_back(
			controller_labels[1].add_variant(CLP_TRIGGER, "sculpt", controller_label_color));
		controller_label_variants[0][InteractionMode::LABELING_2][CLP_TRIGGER].push_back(
			controller_labels[0].add_variant(CLP_TRIGGER, "sculpt", controller_label_color));

		// Shape labels for left controller stick horizontal (sculpt chisel shape)
		controller_label_variants[0][InteractionMode::LABELING_2][CLP_TRACKPAD_LEFT].push_back(
			controller_labels[0].add_variant(CLP_TRACKPAD_LEFT, "<-shape", controller_label_color));
		controller_label_variants[0][InteractionMode::LABELING_2][CLP_TRACKPAD_RIGHT].push_back(
			controller_labels[0].add_variant(CLP_TRACKPAD_RIGHT, "shape->", controller_label_color));

		// Sculpt mode indicator label (shown on left controller)
		sculpt_mode_label_id = text_labels.add_label(
			"Mode: OUTCROP", rgba(0.9f, 0.6f, 0.1f, 1.0f));
		text_labels.place_label(sculpt_mode_label_id,
			vec3(-0.06, 0.0, -0.02), tool_label_ori, CS_LEFT_CONTROLLER, LA_RIGHT, tool_label_scale);
		text_labels.hide_label(sculpt_mode_label_id);
	}

	{	// LABELING_3 mode — control-point annotation (Monica et al. 2026)
		tool_help_label_id[InteractionMode::LABELING_3][1] =
			text_labels.add_label(
				"[Labeling 3 - Control Points]\n"
				"Trigger [Right Ctrl]: hold=aim ray, release=place CP\n"
				"Trigger [Left Ctrl]: toggle ADD / DELETE CP mode\n"
				"Stick <Horizontal> [Left Ctrl]: select param (Omega/alpha_p/alpha_n/alpha_c)\n"
				"Stick <Horizontal> [Right Ctrl]: selected param (left +, right -)\n"
				"Stick <Vertical> [Right Ctrl]: move forward/back\n"
				"Stick Click [Right Ctrl]: confirm labeling\n"
				"Stick <Vertical> [Left Ctrl]: change interaction mode\n"
				"Stick Click [Left Ctrl]: cancel — discard all CPs\n"
				"Grip [Left Ctrl]: grab point cloud\n"
				"Both Grips: scale cloud (spread hands = bigger)\n"
				"Trigger [Right Ctrl] at a menu: press button\n"
				"Grip [Right Ctrl]: grab point cloud\n"
				"Y button [Left Ctrl]: undo last confirmed label\n"
				"X button [Left Ctrl]: toggle instance colors\n"
				"B button [Right Ctrl]: instance++\n"
				"A button [Right Ctrl]: instance--\n",
				tool_label_color);

		auto li = tool_help_label_id[InteractionMode::LABELING_3][1];
		text_labels.place_label(li,
			tool_help_label_offset, tool_label_ori, tool_help_label_coordinate_system, LA_LEFT, tool_label_scale);
		text_labels.hide_label(li);

		// Right stick: increase/decrease selected param
		controller_label_variants[1][InteractionMode::LABELING_3][CLP_TRACKPAD_RIGHT].push_back(
			controller_labels[1].add_variant(CLP_TRACKPAD_RIGHT, "param-", controller_label_color));
		controller_label_variants[1][InteractionMode::LABELING_3][CLP_TRACKPAD_LEFT].push_back(
			controller_labels[1].add_variant(CLP_TRACKPAD_LEFT, "param+", controller_label_color));
		// Left stick: cycle selected param
		controller_label_variants[0][InteractionMode::LABELING_3][CLP_TRACKPAD_RIGHT].push_back(
			controller_labels[0].add_variant(CLP_TRACKPAD_RIGHT, "next param", controller_label_color));
		controller_label_variants[0][InteractionMode::LABELING_3][CLP_TRACKPAD_LEFT].push_back(
			controller_labels[0].add_variant(CLP_TRACKPAD_LEFT, "prev param", controller_label_color));

		// Grip: just grab (no shape-dependent logic in LABELING_3)
		controller_label_variants[1][InteractionMode::LABELING_3][CLP_GRIP].push_back(
			controller_labels[1].add_variant(CLP_GRIP, "grab", controller_label_color));

		controller_label_variants[0][InteractionMode::LABELING_3][CLP_GRIP].push_back(
			controller_labels[0].add_variant(CLP_GRIP, "grab\n(both: scale)", controller_label_color));

		controller_label_variants[1][InteractionMode::LABELING_3][CLP_MENU_BUTTON].push_back(
			controller_labels[1].add_variant(CLP_MENU_BUTTON, "instance++", controller_label_color));
		controller_label_variants[0][InteractionMode::LABELING_3][CLP_MENU_BUTTON].push_back(
			controller_labels[0].add_variant(CLP_MENU_BUTTON, "undo", controller_label_color));
		controller_label_variants[1][InteractionMode::LABELING_3][CLP_SIDE].push_back(
			controller_labels[1].add_variant(CLP_SIDE, "instance--", controller_label_color));
		controller_label_variants[0][InteractionMode::LABELING_3][CLP_SIDE].push_back(
			controller_labels[0].add_variant(CLP_SIDE, "instance\ncolors", controller_label_color));

		// Stick click labels: cancel (left, red) and confirm (right, green)
		controller_label_variants[0][InteractionMode::LABELING_3][CLP_TRACKPAD_CENTER].push_back(
			controller_labels[0].add_variant(CLP_TRACKPAD_CENTER, "cancel", rgba(0.9f, 0.2f, 0.2f, 1.0f)));
		controller_label_variants[1][InteractionMode::LABELING_3][CLP_TRACKPAD_CENTER].push_back(
			controller_labels[1].add_variant(CLP_TRACKPAD_CENTER, "confirm", rgba(0.2f, 0.9f, 0.2f, 1.0f)));

		// Trigger labels for LABELING_3: right = place CP, left = toggle mode
		controller_label_variants[1][InteractionMode::LABELING_3][CLP_TRIGGER].push_back(
			controller_labels[1].add_variant(CLP_TRIGGER, "place CP", controller_label_color));
		controller_label_variants[0][InteractionMode::LABELING_3][CLP_TRIGGER].push_back(
			controller_labels[0].add_variant(CLP_TRIGGER, "place CP", controller_label_color));
	}

	// Instance constraint warning pop-up (shown for 3 s on right controller, same position as tips)
	{
		instance_warning_label_id = text_labels.add_label(
			"Instance locked to a different label!",
			rgba(1.0f, 0.0f, 0.0f, 1.0f));
		text_labels.place_label(instance_warning_label_id,
			vec3(-0.05f, 0.06f, 0.05f), tool_label_ori, tool_help_label_coordinate_system, LA_LEFT, 0.4f);
		text_labels.hide_label(instance_warning_label_id);
	}

	// Session-active mode-change warning (shown for 3 s, same position as instance warning)
	{
		session_warning_label_id = text_labels.add_label(
			"Finish or cancel current session first!",
			rgba(1.0f, 0.5f, 0.0f, 1.0f));
		text_labels.place_label(session_warning_label_id,
			vec3(-0.05f, 0.06f, 0.05f), tool_label_ori, tool_help_label_coordinate_system, LA_LEFT, 0.4f);
		text_labels.hide_label(session_warning_label_id);
	}

	// Painter mode indicator label (shown on left controller)
	{
		painter_mode_label_id = text_labels.add_label(
			"Mode: INPAINT", rgba(0.9f, 0.6f, 0.1f, 1.0f));
		text_labels.place_label(painter_mode_label_id,
			vec3(-0.06, 0.0, -0.02), tool_label_ori, CS_LEFT_CONTROLLER, LA_RIGHT, tool_label_scale);
		text_labels.hide_label(painter_mode_label_id);
	}

	// LABELING_3 CP mode indicator label (shown on left controller)
	{
		cp_mode_label_id = text_labels.add_label(
			"Mode: ADD CP", rgba(0.2f, 0.8f, 1.0f, 1.0f));
		text_labels.place_label(cp_mode_label_id,
			vec3(-0.06, 0.0, -0.02), tool_label_ori, CS_LEFT_CONTROLLER, LA_RIGHT, tool_label_scale);
		text_labels.hide_label(cp_mode_label_id);
	}

	// LABELING_3 Omega max indicator label (shown on left controller, below instance counter)
	{
		std::string omega_text =
			std::string(">>Omega: ") + std::to_string((int)cp_Omega_max) + "\n"
			"  alpha_p: 1.00\n"
			"  alpha_n: 1.00\n"
			"  alpha_c: 0.50";
		cp_omega_label_id = text_labels.add_label(
			omega_text, rgba(0.9f, 0.7f, 0.2f, 1.0f));
		text_labels.place_label(cp_omega_label_id,
			vec3(-0.06, 0.0, -0.06), tool_label_ori, CS_LEFT_CONTROLLER, LA_RIGHT, tool_label_scale);
		text_labels.hide_label(cp_omega_label_id);
	}

	/* {
		tool_help_label_id[InteractionMode::CONFIG][1] =
			text_labels.add_label(
				"[Config]\n"
				"Adjust the size of points and CLOD factor\n"
				"Controller Left\n"
				"   Trackpad: touch left-right to adjust the size of points\n"
				"Controller Right\n"
				"   Trackpad: touch left-right to adjust the CLOD factor\n"
				"Grip buttons\n"
				"	enable/disable point spacing probe\n",
				tool_label_color);
		auto li = tool_help_label_id[InteractionMode::CONFIG][1];
		text_labels.place_label(li,
			tool_help_label_offset, tool_label_ori, tool_help_label_coordinate_system, LA_LEFT, tool_label_scale);
		text_labels.hide_label(li);
	}*/
	controller_label_variants[0][InteractionMode::CONFIG][CLP_TRACKPAD_CENTER].push_back(
		controller_labels[0].add_variant(CLP_TRACKPAD_CENTER, "- <   point size   > +", controller_label_color));
	controller_label_variants[1][InteractionMode::CONFIG][CLP_TRACKPAD_CENTER].push_back(
		controller_labels[1].add_variant(CLP_TRACKPAD_CENTER, "- <   CLOD factor  > +", controller_label_color));
	apply_spacing_label_variant = controller_labels[1].add_variant(CLP_MENU_BUTTON, "apply spacing", controller_label_color);
	controller_label_variants[1][InteractionMode::CONFIG][CLP_MENU_BUTTON].push_back(apply_spacing_label_variant);

	// Trigger label for CONFIG mode (right: measure spacing)
	controller_label_variants[1][InteractionMode::CONFIG][CLP_TRIGGER].push_back(
		controller_labels[1].add_variant(CLP_TRIGGER, "measure", controller_label_color));

	// Set-point HUD label on left controller (shows mode + count + selection)
	{
		teleport_sp_label_id = text_labels.add_label(
			"[SP] Mode: INSTANT", rgba(0.3f, 0.8f, 1.0f, 1.0f));
		text_labels.place_label(teleport_sp_label_id,
			left_tool_label_offset, tool_label_ori, CS_LEFT_CONTROLLER, LA_RIGHT, tool_label_scale);
		text_labels.hide_label(teleport_sp_label_id);
	}

	{
		tool_help_label_id[InteractionMode::TELEPORT][1] =
			text_labels.add_label(
				"[Teleport]\n"
				"Stick <Vertical> [Left Ctrl]: change mode\n"
				"Stick <Vertical> [Right Ctrl]: move forward/back\n"
				"Stick <Horizontal> [Right Ctrl]: background darker/lighter\n"
				"Trigger [Left Ctrl]: toggle INSTANT / SET-POINT mode\n"
				"Trigger [Right Ctrl]: teleport / place set point\n"
				"Stick <Horizontal> [Left Ctrl]: select set point\n"
				"Stick Click [Left Ctrl]: clear all set points\n"
				"B button [Right Ctrl]: teleport to selected set point\n"
				"Grip [either Ctrl]: grab cloud\n"
				"Both Grips: scale cloud (spread hands = bigger)\n"
				"Trigger [Right Ctrl] at a menu: press button\n"
				"A button [Right Ctrl]: reset to table view\n",
				tool_label_color);
		auto li = tool_help_label_id[InteractionMode::TELEPORT][1];
		text_labels.place_label(li,
			tool_help_label_offset, tool_label_ori, tool_help_label_coordinate_system, LA_LEFT, tool_label_scale);
		text_labels.hide_label(li);

		controller_label_variants[1][InteractionMode::TELEPORT][CLP_GRIP].push_back(
			controller_labels[1].add_variant(CLP_GRIP, "grab cloud", controller_label_color));
		controller_label_variants[0][InteractionMode::TELEPORT][CLP_GRIP].push_back(
			controller_labels[0].add_variant(CLP_GRIP, "grab cloud\n(both: scale)", controller_label_color));
		controller_label_variants[1][InteractionMode::TELEPORT][CLP_SIDE].push_back(
			controller_labels[1].add_variant(CLP_SIDE, "reset view", controller_label_color));

		// Right stick horizontal: darken / brighten background
		controller_label_variants[1][InteractionMode::TELEPORT][CLP_TRACKPAD_LEFT].push_back(
			controller_labels[1].add_variant(CLP_TRACKPAD_LEFT, "bg darker", controller_label_color));
		controller_label_variants[1][InteractionMode::TELEPORT][CLP_TRACKPAD_RIGHT].push_back(
			controller_labels[1].add_variant(CLP_TRACKPAD_RIGHT, "bg lighter", controller_label_color));

		// Trigger label for TELEPORT mode
		controller_label_variants[1][InteractionMode::TELEPORT][CLP_TRIGGER].push_back(
			controller_labels[1].add_variant(CLP_TRIGGER, "teleport / place SP", controller_label_color));
		controller_label_variants[0][InteractionMode::TELEPORT][CLP_TRIGGER].push_back(
			controller_labels[0].add_variant(CLP_TRIGGER, "toggle SP mode", controller_label_color));
		// Left stick horizontal: select set point
		controller_label_variants[0][InteractionMode::TELEPORT][CLP_TRACKPAD_LEFT].push_back(
			controller_labels[0].add_variant(CLP_TRACKPAD_LEFT, "prev SP", rgba(0.3f, 0.8f, 1.0f, 1.0f)));
		controller_label_variants[0][InteractionMode::TELEPORT][CLP_TRACKPAD_RIGHT].push_back(
			controller_labels[0].add_variant(CLP_TRACKPAD_RIGHT, "next SP", rgba(0.3f, 0.8f, 1.0f, 1.0f)));
		// Left stick click: clear all set points
		controller_label_variants[0][InteractionMode::TELEPORT][CLP_TRACKPAD_CENTER].push_back(
			controller_labels[0].add_variant(CLP_TRACKPAD_CENTER, "clear SPs", rgba(1.0f, 0.3f, 0.3f, 1.0f)));
		// B button: teleport to selected set point
		controller_label_variants[1][InteractionMode::TELEPORT][CLP_MENU_BUTTON].push_back(
			controller_labels[1].add_variant(CLP_MENU_BUTTON, "goto SP", rgba(0.3f, 0.8f, 1.0f, 1.0f)));
	}

	// Interaction mode indicator label on left controller (always visible)
	{
		interaction_mode_label_id = text_labels.add_label(
			"TELEPORT", rgba(0.2f, 0.7f, 0.9f, 1.0f));
		text_labels.place_label(interaction_mode_label_id,
			vec3(0.0, 0.0, -0.04), tool_label_ori, CS_LEFT_CONTROLLER, LA_CENTER, tool_label_scale);
	}

	{ // point spacing tool
		spacing_tool_template_str =
			"Hold the sphere halfways into a surface and\n"
			"press the Trigger [Right Ctrl] to measure the point spacing.\n"
			"probe position: %f, %f, %f\n"
			"point density: %f pnts/mï¿½\n"
			"point spacing: %f m\n"
			"l0 spacing:    %f m (required by the clod renderer)";
		std::array<char, 512> buff;
		std::snprintf(buff.data(), buff.size(), spacing_tool_template_str.data(), 
			last_measured_position.x(), last_measured_position.y(), last_measured_position.z(), 
			last_measured_point_density, last_measured_point_spacing, last_measured_l0_spacing);
		spacing_tool_label_id = text_labels.add_label(
			std::string(buff.data()),
			tool_label_color);
		text_labels.place_label(spacing_tool_label_id,
			tool_help_label_offset, tool_label_ori, tool_help_label_coordinate_system, LA_LEFT, tool_label_scale);
		text_labels.hide_label(spacing_tool_label_id);
	}

	{
		instance_counter_label_id = text_labels.add_label(
			"Instance: " + std::to_string(instance_counter),
			tool_label_color);
		text_labels.place_label(instance_counter_label_id,
			left_tool_label_offset, tool_label_ori, CS_LEFT_CONTROLLER, LA_RIGHT, tool_label_scale);
		text_labels.hide_label(instance_counter_label_id);
	}

	world.init(ctx);

	box_shaped_selection.init(ctx);
	
	point_cloud_registration.init(ctx);

	return true;
}

///
void pointcloud_labeling_tool::clear(cgv::render::context& ctx)
{
	glDeleteQueries(2, gl_render_query);
	glDeleteQueries(2, reduce_timer_query);

	selection_relabel_prog.destruct(ctx);
	//glDeleteBuffers(1, &point_label_buffer);
	glDeleteBuffers(1, &color_map_buffer);
	glDeleteBuffers(1, &lod_to_color_lut_buffer);
	glDeleteBuffers(1, &clipboard_paste_point_buffer);	
	glDeleteBuffers(1, &clipboard_paste_reduce_ids);
	history_ptr->clear(ctx);
	text_labels.clear(ctx);

	ref_label_shader_manager(ctx, -1);
	cgv::render::ref_cone_renderer(ctx, -1);
	cgv::render::ref_box_renderer(ctx, -1);
	cgv::render::ref_clod_point_renderer(ctx, -1);
	cgv::render::ref_sphere_renderer(ctx, -1);
	cgv::render::ref_arrow_renderer(ctx, -1);
	cgv::render::ref_box_wire_renderer(ctx, -1);
	cgv::render::ref_point_renderer(ctx, -1);

	ref_point_cloud_server(ctx, -1);
	point_server_ptr = nullptr;

	palette.clear(ctx);
	//rgbd_input_palette.clear(ctx);

	world.clear(ctx);
	box_shaped_selection.clear(ctx);
	point_cloud_registration.clear(ctx);

	for (auto& e : reduction_state)
		e.clear(ctx);
	controller_labels[0].clear(ctx);
	controller_labels[1].clear(ctx);

#ifdef _WIN32
	for (const auto& sa : sound_aliases)
		if (!sa.second.empty())
			mciSendStringA(("close " + sa.second).c_str(), nullptr, 0, nullptr);
#endif
	sound_aliases.clear();
}



///
void pointcloud_labeling_tool::init_frame(cgv::render::context& ctx)
{
	//auto start_reduce = std::chrono::steady_clock::now();
	text_labels.init_frame(ctx);
	if (show_controller_labels) {
		controller_labels[0].init_frame(ctx);
		controller_labels[1].init_frame(ctx);
	}

	// the palette is used in every mode: labeling modes show colours and labeling functions,
	// TELEPORT and CONFIG their own function menus (refresh_palette_panel_visibility)
	{
		// advance the yaw follow filter before anything reads the palette pose this frame
		update_palette_anchor();
		update_panel_followers();
		refresh_palette_panel_visibility();
		update_tablet_pointer();
		update_tablet_hold_repeat();
		refresh_button_icon_tints();
		// the labels always live in the same frame the palette is rendered in, no matter
		// whether that is the controller, the follow anchor or a frozen lock frame
		palette.ref_text_labels().set_custom_coordinate_system(current_palette_pose());
		palette.init_frame(ctx);
	}

	// show/hide instance counter label based on mode
	if (instance_counter_label_id != (uint32_t)-1) {
		if (is_labeling_mode(interaction_mode))
			text_labels.show_label(instance_counter_label_id);
		else
			text_labels.hide_label(instance_counter_label_id);
	}

	// show/hide sculpt mode indicator based on mode
	if (sculpt_mode_label_id != (uint32_t)-1) {
		if ((InteractionMode)interaction_mode == InteractionMode::LABELING_2)
			text_labels.show_label(sculpt_mode_label_id);
		else
			text_labels.hide_label(sculpt_mode_label_id);
	}

	// show/hide painter mode indicator based on mode
	if (painter_mode_label_id != (uint32_t)-1) {
		if ((InteractionMode)interaction_mode == InteractionMode::LABELING)
			text_labels.show_label(painter_mode_label_id);
		else
			text_labels.hide_label(painter_mode_label_id);
	}

	// show/hide CP mode indicator based on mode
	if (cp_mode_label_id != (uint32_t)-1) {
		if ((InteractionMode)interaction_mode == InteractionMode::LABELING_3)
			text_labels.show_label(cp_mode_label_id);
		else
			text_labels.hide_label(cp_mode_label_id);
	}

	// show/hide Omega max indicator based on mode
	if (cp_omega_label_id != (uint32_t)-1) {
		if ((InteractionMode)interaction_mode == InteractionMode::LABELING_3)
			text_labels.show_label(cp_omega_label_id);
		else
			text_labels.hide_label(cp_omega_label_id);
	}
	// Show SP HUD label only in TELEPORT mode
	if (teleport_sp_label_id != (uint32_t)-1) {
		if ((InteractionMode)interaction_mode == InteractionMode::TELEPORT)
			text_labels.show_label(teleport_sp_label_id);
		else
			text_labels.hide_label(teleport_sp_label_id);
	}

	// Recompute a pending CP propagation preview here instead of directly in the event
	// handler: the propagation is expensive and holding down the parameter stick would
	// otherwise trigger one full run per input event and stall the vr render loop.
	if (cp_preview_dirty && (InteractionMode)interaction_mode == InteractionMode::LABELING_3) {
		const double elapsed = std::chrono::duration<double>(
			std::chrono::steady_clock::now() - cp_last_preview_time).count();
		if (elapsed >= cp_preview_min_interval)
			cp_update_preview();
	}

	// update visibility of visibility changing labels
	
	if (vr_view_ptr && vr_view_ptr->get_current_vr_state()) {
		vec3 view_dir = -reinterpret_cast<const vec3&>(vr_view_ptr->get_current_vr_state()->hmd.pose[6]);
		
		vec3 view_pos = reinterpret_cast<const vec3&>(vr_view_ptr->get_current_vr_state()->hmd.pose[9]);
		for (int ci = 0; ci < 2; ++ci) {
			if (li_help[ci] == -1)
				continue;
			if (!show_tips) {
				text_labels.hide_label(li_help[ci]);
				continue;
			}
			// always_show_help can also be used for debugging
			// Safely check interaction_mode bounds before array access
			bool show_by_default = (interaction_mode >= 0 && interaction_mode < (int)interaction_mode_help_text_default_visibility.size()) 
				? interaction_mode_help_text_default_visibility[interaction_mode] 
				: false;
			if (always_show_help || allways_show_controller_label[ci] || show_by_default) {
				text_labels.show_label(li_help[ci]);
				continue;
			}
			auto controller_pose = reinterpret_cast<const mat34*>(vr_view_ptr->get_current_vr_state()->controller[ci].pose);
			vec3 controller_dir = cgv::math::pose_orientation(*controller_pose)*vec3(0,0,-1);
			vec3 controller_pos = reinterpret_cast<const vec3&>(vr_view_ptr->get_current_vr_state()->controller[ci].pose[9]);
			float controller_depth = dot(view_dir, controller_pos - view_pos);
			float controller_dist = (view_pos + controller_depth * view_dir - controller_pos).length();
			// show help based on view direction
			if (std::abs(cgv::math::dot(view_dir, controller_dir)) < 0.2 /* && view_dir.y() < 0.05f */ ) {
				text_labels.show_label(li_help[ci]);
			}
			else {
				text_labels.hide_label(li_help[ci]);
			}
		}
	}

	
	/*auto stop_reduce = std::chrono::steady_clock::now();
	std::chrono::duration<double> diff_d = stop_reduce - start_reduce;
	std::cout << "diff_init: " << diff_d.count() << std::endl;*/
}
///
void pointcloud_labeling_tool::draw(cgv::render::context & ctx)
{
	if (fps_watch_file_ptr && log_fps && vr_view_ptr->get_rendered_eye() == 2) {
		frame_time = fps_watch.get_elapsed_time();
		fps_watch.restart();
		*fps_watch_file_ptr << 1.0/frame_time << "\n";
		
	}
	if (adapt_clod && vr_view_ptr->get_rendered_eye() == 2)
	{
		frame_time = fps_watch.get_elapsed_time();
		fps_watch.restart();
		// adapt clod rendering parameters
		frame_rate = 1.0/ frame_time;
		int f = int(frame_rate);
		adapt_parameters(f);
		update_views(&frame_rate);
	}

	//auto start_reduce = std::chrono::steady_clock::now();
	if (disable_main_view && vr_view_ptr->get_rendered_eye() == 2) {
		return; //skip rendering
	}
	
	// some variables required later
	vec4 selection_center_in_view_space;
	vec4 selection_center_in_world_space;
	mat4 view_transform = ctx.get_modelview_matrix(); 	// save the view transfrom before its changed by set_modelview_matrix
	
	// build a view transform for hmd
	if (share_reduction_pass && vr_view_ptr->get_rendered_eye() == 0) {
		for (int i = 0; i < 4; ++i) {
			/*
			for (int j = 0; j < 3; ++j) {
				hmd_reduction_view_transform[i * 4 + j] = vr_view_ptr->get_current_vr_state()->hmd.pose[i * 3 + j];
			}
			*/
			memcpy(&hmd_reduction_view_transform[i * 4], &vr_view_ptr->get_current_vr_state()->hmd.pose[i * 3], 3*sizeof(float));

			hmd_reduction_view_transform[i * 4 + 3] = 0.f;
		}
		hmd_reduction_view_transform[15] = 1.f;
		
		hmd_reduction_view_transform = cgv::math::inv(hmd_reduction_view_transform);
	}
	// points to view matrix used in reduction 
	mat4* reduction_view_transform_ptr = share_reduction_pass  ? &hmd_reduction_view_transform : &view_transform;
		
	//the renderer is accessible over a reference to a singelton but new instances are also possible
	cgv::render::clod_point_renderer& cp_renderer = ref_clod_point_renderer(ctx);
	
	// draw table and floor
	world.draw(ctx);
	
	cp_renderer.set_render_style(source_point_cloud.ref_render_style());
	// set frustum extend
	float frustum_extend = (share_reduction_pass || max_reduction_epoch) ? extended_frustum_size : 1.f;
	cp_renderer.set_frustum_extend(frustum_extend);
	
	//fix pivot point to vr headset position

	vec4 pivot(0, 0, 0, 1);
	if (use_vr_kit_as_pivot) { // if true use the vr kit regardless of rendered eye
		vec4 eye = vr_view_ptr->get_eye_of_kit(0).lift();
		pivot = view_transform * eye;
	}
	cp_renderer.set_pivot_point(pivot);

	// draw if source point cloud is not empty
	if (source_point_cloud.get_nr_points() > 0) {
		//setup shader parameters
		cp_renderer.set_max_drawn_points(ctx, max_points);
		
		mat4 concat_mat_f = point_server_ptr->get_point_cloud_model_transform();
		concat_mat = concat_mat_f;
		ctx.push_modelview_matrix();
		ctx.set_modelview_matrix(ctx.get_modelview_matrix()* concat_mat);

		//choose a shader program based on selection mode
		shader_program* active_label_prog = nullptr;
		if (use_label_prog) {
			static constexpr int selection_color_location = 20;
			auto& shader_manager = ref_label_shader_manager(ctx);
			light_model lighting = enable_lights ? light_model::LM_LOCAL : light_model::LM_NONE;

			if (is_labeling_mode(interaction_mode) && (InteractionMode)interaction_mode != InteractionMode::LABELING_3) {
				// pick shader program, compute selection center and set uniforms based on used shape

				auto start_select = std::chrono::steady_clock::now();
				// the highlight follows the hand that last used a tool
				set_tool_hand(last_tool_hand);
				switch (point_selection_shape) {
				case SS_SPHERE: {
					selection_center_in_world_space = (cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(sphere_style_rhand.radius)).lift();
					selection_center_in_view_space = view_transform * selection_center_in_world_space;

					active_label_prog = &shader_manager.get_clod_render_shader(ctx, SS_SPHERE, lighting);
					vec4 selection_center_and_radius = selection_center_in_world_space;
					selection_center_and_radius.w() = sphere_style_rhand.radius;
					active_label_prog->set_uniform(ctx, "selection_enclosing_sphere", selection_center_and_radius, true);
					active_label_prog->set_uniform(ctx, selection_color_location, point_selection_color);
					break;
				}
				case SS_PLANE:
				{
					selection_center_in_world_space = (cgv::math::pose_position(controller_poses[point_selection_hand]) + curr_offset_rhand).lift();
					selection_center_in_view_space = view_transform * selection_center_in_world_space;

					active_label_prog = &shader_manager.get_clod_render_shader(ctx, SS_PLANE, lighting);
					vec3 normal(1.f, 0.f, 0.f);
					plane_orientation_rhand.rotate(normal);
					vec4 plane = ((plane_invert_selection) ? -1.f : 1.f) * normal.lift(); plane.w() = 0;
					active_label_prog->set_uniform(ctx, "selection_plane_normal", plane, true);
					active_label_prog->set_uniform(ctx, "selection_plane_origin", selection_center_in_world_space, true);
					active_label_prog->set_uniform(ctx, selection_color_location, point_selection_color);
					break;
				}
				case SS_CUBOID: {
					selection_center_in_world_space = (cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(cube_rhand.get_extent().z()*0.5f)).lift();
					selection_center_in_view_space = view_transform * selection_center_in_world_space;

					active_label_prog = &shader_manager.get_clod_render_shader(ctx, SS_CUBOID, lighting);
					active_label_prog->set_uniform(ctx, "selection_box_rotation", cube_orientation_rhand);
					active_label_prog->set_uniform(ctx, "aabb_min_p", cube_rhand.get_min_pnt());
					active_label_prog->set_uniform(ctx, "aabb_max_p", cube_rhand.get_max_pnt());
					active_label_prog->set_uniform(ctx, "selection_box_translation", selection_center_in_world_space, true);
					active_label_prog->set_uniform(ctx, selection_color_location, point_selection_color);
					break;
				}
				case SS_CONE: {
					// Base (circle) at controller pointer tip, narrows outward
					selection_center_in_world_space = (cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(0.0f)).lift();
					selection_center_in_view_space = view_transform * selection_center_in_world_space;

					active_label_prog = &shader_manager.get_clod_render_shader(ctx, SS_CONE, lighting);
					vec4 cone_sphere = selection_center_in_world_space; cone_sphere.w() = cone_height;
					vec4 cone_rot = vec4(cone_orientation_rhand.x(), cone_orientation_rhand.y(), cone_orientation_rhand.z(), cone_orientation_rhand.w());
					active_label_prog->set_uniform(ctx, "selection_cone_sphere", cone_sphere, true);
					active_label_prog->set_uniform(ctx, "selection_cone_rotation", cone_rot, true);
					active_label_prog->set_uniform(ctx, selection_color_location, point_selection_color);
					break;
				}
				case SS_CYLINDER: {
					// Cylinder: nearest shell at pointer tip, center offset outward by radius
					selection_center_in_world_space = (cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(cylinder_radius)).lift();
					selection_center_in_view_space = view_transform * selection_center_in_world_space;

					active_label_prog = &shader_manager.get_clod_render_shader(ctx, SS_CYLINDER, lighting);
					vec4 cyl_params = selection_center_in_world_space; cyl_params.w() = cylinder_radius;
					vec4 cyl_rot = vec4(cylinder_orientation_rhand.x(), cylinder_orientation_rhand.y(), cylinder_orientation_rhand.z(), cylinder_orientation_rhand.w());
					active_label_prog->set_uniform(ctx, "selection_cylinder_params", cyl_params, true);
					active_label_prog->set_uniform(ctx, "selection_cylinder_height", cylinder_height, true);
					active_label_prog->set_uniform(ctx, "selection_cylinder_rotation", cyl_rot, true);
					active_label_prog->set_uniform(ctx, selection_color_location, point_selection_color);
					break;
				}
				default:
					selection_center_in_world_space = (cgv::math::pose_position(controller_poses[point_selection_hand]) + curr_offset_rhand).lift();
					selection_center_in_view_space = view_transform * selection_center_in_world_space;

					active_label_prog = &shader_manager.get_clod_render_shader(ctx, SS_NONE, lighting);
				}
				auto stop_select = std::chrono::steady_clock::now();
				set_tool_hand(1);
				diff_select = stop_select - start_select;
			}
			else { //no labeling
				active_label_prog = &shader_manager.get_clod_render_shader(ctx, SS_NONE, lighting);
			}

			if (enable_lights)
				ctx.set_current_lights(*active_label_prog);
			
			//set model matrix
			static constexpr int model_mat_loc = 1; //active_label_prog->set_uniform(ctx, "model_mat", concat_mat_f);
			static constexpr int color_based_on_lods_loc = 2;
			static constexpr int visible_groups_loc = 21;
			active_label_prog->set_uniform(ctx, model_mat_loc, concat_mat_f);
			active_label_prog->set_uniform(ctx, color_based_on_lods_loc, color_based_on_lod);
			active_label_prog->set_uniform(ctx, visible_groups_loc, visible_point_groups);
			active_label_prog->set_uniform(ctx, "instance_multiplier", (GLint)instance_multiplier);
			active_label_prog->set_uniform(ctx, "show_instance_colors", show_instance_colors);
		}

		{	// draw point cloud
			auto& chunked_points = point_server_ptr->ref_chunks();
			
			// debug: print chunks rendered in last pass (only without distributed reduction mode) 
			//std::cout << "rendered chunks: (" << visible_chunks.size() << "//"<< /*chunked_points.get_filled_chunks_ids().size() <<*/ ")\n";
			
			if (active_label_prog) {
				cp_renderer.set_prog(*active_label_prog);
			}

			int rendered_eye = vr_view_ptr->get_rendered_eye();

			// on demand initialization of reduction buffers for incremental mode
			if (max_reduction_epoch != 0 || share_reduction_pass) {
				if (rendered_eye >= reduction_state.size()) {
					int old_size = reduction_state.size();
					int new_size = rendered_eye+1;
					reduction_state.resize(new_size);
					for (int i = old_size; i < new_size; ++i) {
						reduction_state[i].init(ctx);
						reduction_state[i].resize(max_points);
					}
				}
			}
				
			if (cp_renderer.enable(ctx, *reduction_view_transform_ptr * concat_mat_f)) {

				std::chrono::steady_clock::time_point start_reduce, stop_reduce;

				//detect vr devices based on render pass
				bool run_reduction = (!share_reduction_pass) || (rendered_eye == 0);

				// reduction phase of clod rendering, can run in incremental mode or all at once
				if (run_reduction) {
					// measure cpu and gpu side
					if (enable_performance_stats && rendered_eye == monitored_eye) {
						start_reduce = std::chrono::steady_clock::now();
						if (!poll_reduce_timer_data){
							glQueryCounter(reduce_timer_query[0], GL_TIMESTAMP);
						}
					}
					
					// if incremental reduction is used
					if (max_reduction_epoch) {
						int selected_eye = rendered_eye;
						if (share_reduction_pass) { //implicit && share_reduction_pass && vr_view_ptr->get_rendered_eye() == 0, see run_reduction
							selected_eye = 0;
						}

						auto& current_state = reduction_state[selected_eye];
						int current_epoch = current_state.reduction_epoch;
						int visible_ix = current_state.visible_buffer_ix;
						int index = visible_ix;
						int reduce_index = ((~visible_ix) & 0x01);

						// reset reduction state and initialize
						if (current_epoch == 0) {
							if (!skip_frustum_culling) {
								dmat4 projection = ctx.get_projection_matrix();
								//extend frustum for reduce
								projection(0, 0) *= 1.f / frustum_extend;
								projection(1, 1) *= 1.f / frustum_extend;

								dmat4 transform = projection * ctx.get_modelview_matrix();
									
								// extract frustum planes
								std::array<vec4, 6> frustum_planes;
								vec4 p4 = transform.row(3);
								for (int i = 0; i < 3; ++i) {
									frustum_planes[(i << 1)] = p4 - transform.row(i);
									frustum_planes[(i << 1) + 1] = p4 + transform.row(i);
								}
								// find visible chunks by frustum culling
								current_state.visible_chunks.clear();
								chunked_points.intersect_frustum(frustum_planes.data(), current_state.visible_chunks);
							}
							else {
								current_state.visible_chunks.clear();
								chunked_points.copy_chunk_ptrs(current_state.visible_chunks);
							}


							current_state.reduction_demand_processed = 0;
							current_state.chunk_iterator = current_state.visible_chunks.cbegin();
							unsigned num_frustum_points = 0;
							for (auto& ch : current_state.visible_chunks) {
								num_frustum_points += ch->size();
							}
							current_state.reduction_demand = num_frustum_points;

							cp_renderer.enable_buffer_manager(current_state.reduced_points[reduce_index]);
							cp_renderer.reduce_buffer_init(ctx, true);
						}
						else {
							// initialize reduction but keep draw parameters
							cp_renderer.enable_buffer_manager(current_state.reduced_points[reduce_index]);
							cp_renderer.reduce_buffer_init(ctx, false);
						}

						//compute a limit where to stop process further chunks
						int limit = std::max(1,(++current_epoch * (int)current_state.reduction_demand) / max_reduction_epoch);
								
						int processed = current_state.reduction_demand_processed;
						auto visible_chunks_end = current_state.visible_chunks.cend();
								
						// reduce chunks
						for (auto it = current_state.chunk_iterator; it != visible_chunks_end; ++it) {
							const chunk<LODPoint>& ch = **it;
							cp_renderer.reduce_buffer(ctx, ch.point_buffer(), ch.id_buffer(), 0, ch.size());
							processed += (int)ch.size();

							if (processed > limit) {
								current_state.chunk_iterator = ++it;
								break;
							}
						}
						current_state.reduction_demand_processed = processed;

						if (current_epoch >= max_reduction_epoch) {
							//swap buffers, reset
							current_state.visible_buffer_ix ^= 1;
							current_state.reduction_epoch = 0;
							//keep current buffers enabled for drawing
						}
						else {
							//reenable to draw buffers
							cp_renderer.enable_buffer_manager(current_state.reduced_points[index]);
							current_state.reduction_epoch = current_epoch;
						}
						cp_renderer.reduce_buffer_finish(ctx);
					}
					else {
						if (skip_frustum_culling) { // if frustum culling is disabled on chunk level
							if (share_reduction_pass) // store reduction in a extra buffer for reuse
								cp_renderer.enable_buffer_manager(reduction_state[0].reduced_points[0]);
							cp_renderer.reduce_buffer_init(ctx);
							//iterate all chunks
							for (auto& ic_pair : chunked_points) {
								auto& ch = *ic_pair.second;
								cp_renderer.reduce_buffer(ctx, ch.point_buffer(), ch.id_buffer(), 0, ch.size());
							}
							cp_renderer.reduce_buffer_finish(ctx);
						}
						else {
							if (share_reduction_pass) // store reduction in a extra buffer for reuse
								cp_renderer.enable_buffer_manager(reduction_state[0].reduced_points[0]);

							dmat4 projection = ctx.get_projection_matrix();
							dmat4 transform = projection * ctx.get_modelview_matrix();

							//extract frustum planes
							std::array<vec4, 6> frustum_planes;
							vec4 p4 = transform.row(3);
							for (int i = 0; i < 3; ++i) {
								frustum_planes[(i << 1)] = p4 - transform.row(i);
								frustum_planes[(i << 1) + 1] = p4 + transform.row(i);
							}


							// initialize reduce
							cp_renderer.reduce_buffer_init(ctx);

							if (draw_chunk_bounding_boxes)
								visible_chunks.clear();

							//find visible chunks and reduce
							for (auto& ic_pair : chunked_points) {
								auto& ch = *ic_pair.second;
								if (chunks<LODPoint>::intersects_frustum(frustum_planes.data(), ch)) {
									cp_renderer.reduce_buffer(ctx, ch.point_buffer(), ch.id_buffer(), 0, ch.size());
									//store which chunks are considered visible for visual debugging
									if (draw_chunk_bounding_boxes)
										visible_chunks.emplace_back(ic_pair.first, ic_pair.second.get());
								}
							}
							cp_renderer.reduce_buffer_finish(ctx);
						}
					}
				

					if (enable_performance_stats && rendered_eye == monitored_eye) {
						stop_reduce = std::chrono::steady_clock::now();
						diff_reduce_cpu = stop_reduce - start_reduce;
						if (!poll_reduce_timer_data) {
							glQueryCounter(reduce_timer_query[1], GL_TIMESTAMP);
							poll_reduce_timer_data = true;
						}
					}
							
				} // run reduction end
				

				// bind labels and color map buffers for drawing colored labels or color points based on lod
				glBindBufferBase(GL_SHADER_STORAGE_BUFFER, pct::point_cloud_server::point_labels_layout_pos, chunked_points.get_attribute(label_attribute_id).buffer_name());
				glBindBufferBase(GL_SHADER_STORAGE_BUFFER, color_map_layout_pos, color_map_buffer);
				glBindBufferBase(GL_SHADER_STORAGE_BUFFER, lod_color_map_pos, lod_to_color_lut_buffer);
				
				if (enable_lights)
					glBindBufferBase(GL_SHADER_STORAGE_BUFFER, pct::point_cloud_server::point_normals_layout_pos, chunked_points.get_attribute(normal_attribute_id).buffer_name());
				glCheckError();
					
				if (share_reduction_pass) // enable stored buffer
				{
					if (max_reduction_epoch) {
						cp_renderer.enable_buffer_manager(reduction_state[0].reduced_points[reduction_state[0].visible_buffer_ix]);
					}
					else {
						cp_renderer.enable_buffer_manager(reduction_state[0].reduced_points[0]);
					}
				}
					


				if (enable_performance_stats && (rendered_eye == monitored_eye) && !poll_query_data) {
					// insert a query into the pipeline for the monitored eye. the results are read later in the init_frame method
					glQueryCounter(gl_render_query[0], GL_TIMESTAMP);
					cp_renderer.draw_points(ctx);
					glQueryCounter(gl_render_query[1], GL_TIMESTAMP);
					poll_query_data = true;
				} else {
					cp_renderer.draw_points(ctx);
				}	
					
				if (rendered_eye == 0 && clod_controller.targeted_visible_points) {
					clod_controller.control(source_point_cloud.ref_render_style(), cp_renderer.num_reduced_points(), 1.f / 90.f);
					update_member(&source_point_cloud.ref_render_style().CLOD);
				}

				cp_renderer.disable(ctx);
				cp_renderer.disable_buffer_manager();
			}

			if (draw_chunk_bounding_boxes) {
				std::vector<box3> chunk_bbs;
				std::vector<rgb> chunk_bbs_colors;
				for (auto& chunk : visible_chunks) {
					chunk_bbs.push_back(chunk.second->bounding_box());
					chunk_bbs_colors.emplace_back(0.1, 0.1, 0.87);
				}

				if (visible_chunks.size() > 0) {
					box_wire_renderer& br = ref_box_wire_renderer(ctx);
					br.set_render_style(box_style);
					br.set_box_array(ctx, chunk_bbs);
					br.set_color_array(ctx, chunk_bbs_colors);
					br.render(ctx, 0, chunk_bbs.size());
				}
			}
			//debug: show highlighted chunks
				
			if (highlighted_chunks.size() > 0){
				std::vector<box3> chunk_bbs;
				std::vector<rgb> chunk_bbs_colors;
				for (auto& chunk : highlighted_chunks) {
					chunk_bbs.push_back(chunk.second->bounding_box());
					chunk_bbs_colors.emplace_back(0.87, 0.1, 0.1);
				}

				box_wire_renderer& br = ref_box_wire_renderer(ctx);
				br.set_render_style(box_style);
				br.set_box_array(ctx, chunk_bbs);
				br.set_color_array(ctx, chunk_bbs_colors);
				br.render(ctx, 0, chunk_bbs.size());
			}
			if (highlighted_points.size() > 0) {
				auto& sr = ref_sphere_renderer(ctx);
				std::vector<rgb8> colors(highlighted_points.size(), rgb8(255, 10, 255));
				std::vector<float> radii(highlighted_points.size(), teleport_ray_radius);
				sr.set_position_array(ctx, highlighted_points);
				sr.set_color_array(ctx, colors);
				sr.set_radius_array(ctx, radii);
				sr.render(ctx, 0, highlighted_points.size());
			}
		}
		ctx.pop_modelview_matrix();


		//collect data
		if (enable_performance_stats){
			if (poll_query_data) {
				GLuint64 data[2] = { 0,0 };
				GLint stop_timer_available = 0;
				glGetQueryObjectiv(gl_render_query[1], GL_QUERY_RESULT_AVAILABLE, &stop_timer_available);

				if (stop_timer_available) {
					GLuint64 data[2] = { 0 ,0 };
					glGetQueryObjectui64v(gl_render_query[0], GL_QUERY_RESULT, &data[0]);
					glGetQueryObjectui64v(gl_render_query[1], GL_QUERY_RESULT, &data[1]);

					diff_draw = data[1] - data[0];
					poll_query_data = false;

					// record data
					draw_time.update(diff_draw);

					reduce_time_cpu.update(diff_reduce_cpu.count());
					avg_reduce_time_cpu_view = reduce_time_cpu.average<double>() * 1e3;  //in milli seconds
					avg_draw_time_view = draw_time.average<double>() / 1e6; //in milli seconds
					update_views(&avg_reduce_time_cpu_view);
					update_views(&avg_draw_time_view);
					if (draw_watch_file_ptr && log_draw_time && vr_view_ptr->get_rendered_eye() == 0) {
						*draw_watch_file_ptr << static_cast<double>(draw_time.average<double>()) / 1e6 << "\n";
					}
					if (reduce_cpu_watch_file_ptr && log_reduce_cpu_time && vr_view_ptr->get_rendered_eye() == 0) {
						*reduce_cpu_watch_file_ptr << static_cast<double>(reduce_time_cpu.average<double>()) * 1e3 << "\n";
					}
				}
			}
			//measure the reduce time on GPU
			if (poll_reduce_timer_data) {
				GLuint64 data[2] = { 0,0 };
				GLint stop_timer_available = 0;
				glGetQueryObjectiv(reduce_timer_query[1], GL_QUERY_RESULT_AVAILABLE, &stop_timer_available);
				if (stop_timer_available) {
					glGetQueryObjectui64v(reduce_timer_query[0], GL_QUERY_RESULT, &data[0]);
					glGetQueryObjectui64v(reduce_timer_query[1], GL_QUERY_RESULT, &data[1]);
					diff_reduce_gpu = data[1]-data[0];
					poll_reduce_timer_data = false;
					reduce_time_gpu.update(diff_reduce_gpu);
					avg_reduce_time_gpu_view = reduce_time_gpu.average<double>() / 1e6;
					update_views(&avg_reduce_time_gpu_view);
					if (reduce_watch_file_ptr && log_reduce_time && vr_view_ptr->get_rendered_eye() == 1) {
						*reduce_watch_file_ptr << static_cast<double>(reduce_time_gpu.average<double>()) / 1e6 << "\n";
					}
				}
			}
			//measure labeling time on GPU
			GLuint64 diff_labeling_gpu;
			if (point_server_ptr->poll_labeling_time(diff_labeling_gpu)) {
				labeling_time_gpu.update(diff_labeling_gpu);
				avg_labeling_time_gpu = labeling_time_gpu.average<double>() / 1e6;
				last_labeling_time_gpu = static_cast<double>(diff_labeling_gpu) / 1e6;
				update_views(&avg_labeling_time_gpu);
				update_views(&last_labeling_time_gpu);
				if (labeling_watch_file_ptr && log_labeling_gpu_time && vr_view_ptr->get_rendered_eye() == 1) {
					*labeling_watch_file_ptr << static_cast<double>(diff_labeling_gpu) / 1e6 << "\n";
				}
			}
		}
	}

	// draw intersection points
	if (!intersections.points.empty()) {
		auto& sr = cgv::render::ref_sphere_renderer(ctx);
		sr.set_position_array(ctx, intersections.points);
		sr.set_color_array(ctx, intersections.colors);
		sr.set_render_style(srs);
		sr.render(ctx, 0, intersections.points.size());
	}

	/*if (pc_1.get_nr_points() > 0)
	{
		auto& pr = ref_point_renderer(ctx);
		pr.set_render_style(point_style);

		size_t nr_points = (size_t)pc_1.get_nr_points();
		if (nr_points > 0) {
			pr.set_position_array(ctx, &pc_1.pnt(0), nr_points);
			pr.set_color_array(ctx, &pc_1.clr(0), nr_points);
			pr.render(ctx, 0, nr_points);
		}
	}

	if (pc_2.get_nr_points() > 0)
	{
		auto& pr = ref_point_renderer(ctx);
		pr.set_render_style(point_style);

		size_t nr_points = (size_t)pc_2.get_nr_points();
		if (nr_points > 0) {
			pr.set_position_array(ctx, &pc_2.pnt(0), nr_points);
			pr.set_color_array(ctx, &pc_2.clr(0), nr_points);
			pr.render(ctx, 0, nr_points);
		}
	}*/

	// draw vr stuff
	if (is_selecting_mode)
	{
		//render_candidate_modes(ctx,);
	}
	rgb arrow_color(0.4f);
	if (is_labeling_mode(interaction_mode) && palette.object_id_is_valid(picked_sphere_index)) {
		const rgba& lc = palette.object_color(picked_sphere_index);
		arrow_color = rgb(lc.R(), lc.G(), lc.B());
	}
	render_a_handhold_arrow(ctx, arrow_color, 0.1f, 1);
	if (is_labeling_mode(interaction_mode))
		render_a_handhold_arrow(ctx, arrow_color, 0.1f, 0);
	// near a menu only the pointer arrow and the cursor disc remain; hide_tool refers to the right hand
	const bool hide_tool = tablet_blocks_tool(1);

	// TELEPORT and CONFIG menus live in the same palette frame as the labeling palette
	if (!is_labeling_mode(interaction_mode)) {
		if (palette_position == PalettePosition::HEADON)
			palette.render_palette(ctx, hmd_trans_palette);
		else
			palette.render_palette(ctx, current_palette_pose());
	}

	switch ((InteractionMode)interaction_mode) {
	case InteractionMode::TELEPORT: {
		if (vr_view_ptr) {
			const vr::vr_kit_state* state_ptr = vr_view_ptr->get_current_vr_state();
			static constexpr int cid = 1;
			//test cylinder chunk intersection
			mat4 t_model = cgv::math::transpose(concat_mat);
			mat4 inv_model = cgv::math::inv(concat_mat);
			vec4 pos = inv_model * controller_poses[cid].col(3).lift();

			vec4 ray_direction = -controller_poses[cid].col(2).lift(); ray_direction.w() = 0;
			vec4 ray_orth_direction = controller_poses[cid].col(0).lift(); ray_direction.w() = 0;

			ray_direction = t_model * ray_direction;
			ray_orth_direction = t_model * ray_orth_direction;
		}
		if (vr_view_ptr && is_tp_floor) {
			std::array<vec3, 4> P;
			std::array<float, 4> R;
			std::array<rgb, 4> C;
			size_t array_index = 0;
			constexpr float ray_length = 1.2;
			const vr::vr_kit_state* state_ptr = vr_view_ptr->get_current_vr_state();
			if (state_ptr) {
				for (int ci = 0; ci < 1; ++ci) if (state_ptr->controller[ci].status == vr::VRS_TRACKED && ci == 0) {
					vec3 ray_origin, ray_direction;
					state_ptr->controller[ci].put_ray(&ray_origin(0), &ray_direction(0));
					P[array_index] = ray_origin;
					R[array_index] = 0.002f;
					P[array_index + 1] = ray_origin + ray_length * ray_direction;
					R[array_index + 1] = 0.003f;
					rgb c(float(1 - ci), 0.5f, float(ci));
					C[array_index] = c;
					C[array_index + 1] = c;
					array_index += 2;
				}
			}
			if (!P.empty() && !C.empty()) {
				auto& cr = cgv::render::ref_cone_renderer(ctx);
				cr.set_render_style(cone_style);
				cr.set_position_array(ctx, P.data(), array_index);
				cr.set_color_array(ctx, C.data(), array_index);
				cr.set_radius_array(ctx, R.data(), array_index);
				cr.render(ctx, 0, P.size());
			}
		}
		{
			const vr::vr_kit_state* state_ptr = vr_view_ptr->get_current_vr_state();
			vec3 ray_origin, ray_direction;
			state_ptr->controller[1].put_ray(&ray_origin(0), &ray_direction(0));
			auto& sr = ref_sphere_renderer(ctx);

			auto dir = cgv::math::pose_orientation(controller_poses[1]) * vec3(1.f, 0.f, 0.f);
			std::vector<vec3> ray;
			float ray_length = 1e3;
			rgb ray_color(1.f, 0.5f, 0.f);
			if (draw_teleport_destination) {
				float r = std::max(0.05, teleport_spere_radius_factor * teleport_destination_t);
				sr.set_position(ctx, teleport_destination_point);
				sr.set_radius_array(ctx, &r, 1);
				sr.set_color(ctx, rgb(0.3, 0.0, 0.5));
				sr.set_render_style(sphere_style_rhand);
				sr.render(ctx, 0, 1);
				ray_length = cgv::math::dot(ray_direction, teleport_destination_point - ray_origin);
				ray_color = rgb(0.f, 0.5f, 1.f);
			}

			// Draw set-point markers (only visible in TELEPORT mode)
			if ((InteractionMode)interaction_mode == InteractionMode::TELEPORT && !teleport_set_points.empty()) {
				mat4 _l2w = point_server_ptr->get_point_cloud_model_transform();
				for (int _si = 0; _si < (int)teleport_set_points.size(); ++_si) {
					const SetPoint& _sp = teleport_set_points[_si];
					// Transform local SP position to world space each frame
					vec4 _wp4 = _l2w * vec4(_sp.local_position, 1.0f);
					vec3 _wpos(_wp4.x(), _wp4.y(), _wp4.z());
					// One tenth of original size
					float _r = std::max(0.004f, (float)(teleport_spere_radius_factor * _sp.hit_t * 0.1f));
					sr.set_position(ctx, _wpos);
					sr.set_radius_array(ctx, &_r, 1);
					// Selected SP is bright cyan, others are darker teal
					sr.set_color(ctx, _si == teleport_selected_sp
						? rgb(0.0f, 1.0f, 0.9f) : rgb(0.0f, 0.4f, 0.5f));
					sr.set_render_style(sphere_style_rhand);
					sr.render(ctx, 0, 1);
				}
			}

			//draw if trigger is pressed
			if (!hide_tool && show_teleport_ray && vr_view_ptr->get_current_vr_state()->controller[1].axes[2] > throttle_threshold) {
				std::array<vec3, 2> P;
				std::array<float, 2> R;
				std::array<rgb, 2> C;

				P[0] = ray_origin + curr_offset_rhand; //offset so the ray begins at the arrows end
				P[1] = ray_origin + ray_length * ray_direction;
				R[0] = R[1] = teleport_ray_radius;
				C[0] = C[1] = ray_color;

				auto& cr = cgv::render::ref_cone_renderer(ctx);
				cr.set_render_style(cone_style);
				cr.set_position_array(ctx, P.data(), 2);
				cr.set_color_array(ctx, C.data(), 2);
				cr.set_radius_array(ctx, R.data(), 2);
				cr.render(ctx, 0, P.size());
			}
			else if (!hide_tool) {
				//render sphere on hand
				sr.set_position(ctx, controller_poses[1].col(3) + curr_offset_rhand);
				float r = 0.0075f;
				rgb c(0.3, 0.0, 0.5);
				sr.set_radius_array(ctx, &r, 1);
				sr.set_color_array(ctx, &c, 1);
				sr.set_render_style(sphere_style_rhand);
				sr.render(ctx, 0, 1);
			}

		}
		break;
	}
	case InteractionMode::LABELING_3:
	case InteractionMode::LABELING_2:
	case InteractionMode::LABELING: {
		// The bottom toggle panel always stays visible; the wrist pose only gates the colour and
		// function panels, which refresh_palette_panel_visibility() handles.
		if (palette_position == PalettePosition::HEADON)
		{
			palette.render_palette(ctx, hmd_trans_palette);
		}
		else
			palette.render_palette(ctx, current_palette_pose());

		//set color
		rgba color;
		if (palette.object_id_is_valid(picked_sphere_index)) {
			color = palette.object_color(picked_sphere_index); //copy picked from picked sphere
		}
		else {
			color = rgba(0.4);// gray for invalid ids
		}


		//draw picked shape on both vr controllers (not in LABELING_3 — uses ray instead)
		if ((InteractionMode)interaction_mode != InteractionMode::LABELING_3) {
			for (unsigned hand = 0; hand < 2; ++hand) {
				if (tablet_blocks_tool(hand))
					continue;
				set_tool_hand(hand);
				if (point_editing_tool == pallete_tool::PT_BRUSH) {
					switch (point_selection_shape) {
					case SS_SPHERE:
						render_palette_sphere_on_rhand(ctx, color);
						break;
					case SS_PLANE:
						render_palette_plane_on_rhand(ctx, color);
						break;
					case SS_CUBOID:
						render_palette_cube_on_rhand(ctx, color);
						break;
					case SS_CONE:
						render_palette_cone_on_rhand(ctx, color);
						break;
					case SS_CYLINDER:
						render_palette_cylinder_on_rhand(ctx, color);
						break;
					}
				}
				else if (point_editing_tool == pallete_tool::PT_SELECTION) {
					//this is for copy selection
					glDisable(GL_CULL_FACE);
					glEnable(GL_BLEND);
					glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
					sphere_style_rhand.material.set_transparency(0.4);
					auto& sr = cgv::render::ref_sphere_renderer(ctx);
					float radius = box_shaped_selection.corner_node_radius();
					sr.set_render_style(sphere_style_rhand);
					const vec3 tip = cgv::math::pose_position(controller_poses[hand]) + curr_offset_rhand;
					sr.set_position_array(ctx, &tip, 1);
					sr.set_color_array(ctx, &color, 1);
					sr.set_radius_array(ctx, &radius, 1);
					sr.render(ctx, 0, 1);
					glDisable(GL_BLEND);
				}
			}
			set_tool_hand(1);

			// draw selection / constraints box
			if (point_editing_tool == pallete_tool::PT_SELECTION || box_shaped_selection_is_constraint) {
				box_shaped_selection.draw(ctx);
			}
		}

		// --- LABELING_3: draw ray, hit indicator, and confirmed control points ---
		if ((InteractionMode)interaction_mode == InteractionMode::LABELING_3 && cp_knn_ready.load()) {
			auto& sr = cgv::render::ref_sphere_renderer(ctx);
			sr.set_render_style(sphere_style_rhand);
			mat4 model = concat_mat; // float precision model transform

			// Draw ray and hit indicator of every hand whose trigger is held
			for (int hand = 0; hand < 2; ++hand) {
			if (cp_ray_active[hand] && vr_view_ptr) {
				const vr::vr_kit_state* state_ptr = vr_view_ptr->get_current_vr_state();
				if (state_ptr) {
					vec3 ray_origin, ray_direction;
					state_ptr->controller[hand].put_ray(&ray_origin(0), &ray_direction(0));

					float ray_length = 1e3f;
					rgb ray_color(0.8f, 0.2f, 0.8f); // purple ray
					if (cp_hit_valid[hand]) {
						ray_length = cgv::math::dot(ray_direction, cp_hit_point[hand] - ray_origin);
						ray_color = rgb(0.4f, 0.9f, 0.4f); // green when hitting

						// Draw hit sphere on the point cloud surface
						float hit_r = std::max(0.003f, 0.008f * cp_hit_t[hand]);
						sr.set_position(ctx, cp_hit_point[hand]);
						sr.set_radius_array(ctx, &hit_r, 1);
						rgb hit_color = cp_subtractive_mode ? rgb(1.f, 0.2f, 0.2f) : rgb(0.2f, 1.f, 0.2f);
						sr.set_color(ctx, hit_color);
						sr.render(ctx, 0, 1);
					}

					// Draw the ray cylinder
					std::array<vec3, 2> P;
					std::array<float, 2> R;
					std::array<rgb, 2> C;
					P[0] = ray_origin + hand_offset[hand];
					P[1] = ray_origin + ray_length * ray_direction;
					R[0] = R[1] = teleport_ray_radius * 0.25f;
					C[0] = C[1] = ray_color;

					auto& cr = cgv::render::ref_cone_renderer(ctx);
					cr.set_render_style(cone_style);
					cr.set_position_array(ctx, P.data(), 2);
					cr.set_color_array(ctx, C.data(), 2);
					cr.set_radius_array(ctx, R.data(), 2);
					cr.render(ctx, 0, 2);
				}
			}
			}

			// Draw confirmed control points as larger labeled spheres
			if (!cp_control_points.empty()) {
				std::vector<vec3> cp_pos;
				std::vector<rgb> cp_colors;
				for (size_t i = 0; i < cp_control_points.size(); ++i) {
					const auto& cp = cp_control_points[i];
					if ((size_t)cp.point_index >= source_point_cloud.get_nr_points()) continue;
					const auto& p_model = source_point_cloud.pnt(cp.point_index);
					vec4 pw = model * vec3(p_model.x(), p_model.y(), p_model.z()).lift();
					cp_pos.push_back(vec3(pw.x(), pw.y(), pw.z()));
					// Use palette color for the label
					rgba lc = rgba(1.f, 1.f, 0.f, 1.f);
					if (palette.object_id_is_valid((int)cp.label)) {
						lc = palette.object_color((int)cp.label);
					}
					cp_colors.push_back(rgb(lc.R(), lc.G(), lc.B()));
				}
				if (!cp_pos.empty()) {
					const float CP_MARKER_R = 0.004f;
					std::vector<float> radii(cp_pos.size(), CP_MARKER_R);
					sr.set_position_array(ctx, cp_pos.data(), cp_pos.size());
					sr.set_color_array(ctx, cp_colors.data(), cp_colors.size());
					sr.set_radius_array(ctx, radii.data(), radii.size());
					sr.render(ctx, 0, cp_pos.size());
				}
			}
		}

		break;
	}
	}

	// draw trajectory of hmd
	if (!trajectory_points.empty() && (tra_hmd || is_show_tra)) {
		auto& rcr = cgv::render::ref_cone_renderer(ctx);
		rcr.set_render_style(rcrs);
		std::vector<vec3> P;
		trajectory_color.clear();
		draw_hmd_tra(P, trajectory_color);
		rcr.set_position_array(ctx, P);
		rcr.set_color_array(ctx, trajectory_color);
		rcr.render(ctx, 0, P.size());
	}

	if (spacing_tool_enabled && !hide_tool) {
		render_palette_sphere_on_rhand(ctx, rgba(0.4, 0.4, 0.8, 0.4));
	}

	for (int cursor_hand = 0; cursor_hand < 2; ++cursor_hand) {
		if (!tablet_focus[cursor_hand] && !tablet_captured[cursor_hand])
			continue;
		const mat34 pose = current_palette_pose();
		const vec3 c = pose * tablet_cursor_local[cursor_hand].lift();
		vec3 n = cgv::math::pose_orientation(pose) * tablet_normal_local[cursor_hand];
		n = cgv::math::normalize(n);
		// thin capped cylinder lying on the panel = flat disc; it shrinks while a button is held
		const float r = (tablet_captured[cursor_hand] && tablet_pressed_object[cursor_hand] >= 0) ? 0.75f * tablet_cursor_radius : tablet_cursor_radius;
		auto& cr = cgv::render::ref_cone_renderer(ctx);
		cr.set_render_style(tablet_cursor_style);
		// the cursor must never be covered by the button icons it points at
		const GLboolean depth_test_was_on = glIsEnabled(GL_DEPTH_TEST);
		glDisable(GL_DEPTH_TEST);
		// each disc gets its own full set of arrays; the black one sits slightly in front of the white outline
		auto draw_disc = [&](float radius, rgb color, float offset) {
			std::array<vec3, 2> P = { c + (offset - 0.0008f) * n, c + (offset + 0.0008f) * n };
			std::array<float, 2> R = { radius, radius };
			std::array<rgb, 2> C = { color, color };
			cr.set_position_array(ctx, P.data(), 2);
			cr.set_radius_array(ctx, R.data(), 2);
			cr.set_color_array(ctx, C.data(), 2);
			cr.render(ctx, 0, 2);
		};
		draw_disc(1.25f * r, rgb(1.f), 0.f);
		draw_disc(r, rgb(0.f), 0.0005f);
		if (depth_test_was_on)
			glEnable(GL_DEPTH_TEST);
	}
	
	if (show_text_labels) {
		text_labels.draw(ctx);
	}
	if (show_controller_labels && show_tips) {
		controller_labels[0].update_coordinate_systems();
		controller_labels[0].draw(ctx);
		controller_labels[1].update_coordinate_systems();
		controller_labels[1].draw(ctx);
	}

	ctx.push_modelview_matrix();
	
	//ctx.mul_modelview_matrix(point_server_ptr->get_point_cloud_model_transform());
	//ctx.mul_modelview_matrix();
	//ctx.mul_modelview_matrix(cgv::math::scale4<float>(0.0005f, 0.0005f, 0.0005f));
	
	if (show_vertices) {
		/*sphere_renderer& sr = ref_sphere_renderer(ctx);
		sr.set_render_style(s_style);
		sr.set_position_array(ctx, M.get_positions());
		if (M.has_colors())
			sr.set_color_array(ctx, *reinterpret_cast<const std::vector<rgb>*>(M.get_color_data_vector_ptr()));
		sr.render(ctx, 0, M.get_nr_positions());*/
	}
	if (show_wireframe) {
		/*cone_renderer& cr = ref_cone_renderer(ctx);
		cr.set_render_style(c_style);
		if (cr.enable(ctx)) {
			mesh_info.draw_wireframe(ctx);
			cr.disable(ctx);
		}*/
	}
	if (show_surface) {
		draw_surface(ctx, false);
	}
	ctx.pop_modelview_matrix();
	/*auto stop_reduce = std::chrono::steady_clock::now();
	std::chrono::duration<double> diff_d = stop_reduce - start_reduce;
	std::cout << "diff_d: " << diff_d.count() << std::endl;*/
}
///
void pointcloud_labeling_tool::finish_draw(cgv::render::context& ctx) {

}

void pointcloud_labeling_tool::on_device_change(void* kit_handle, bool attach)
{
	
}

void pointcloud_labeling_tool::render_candidate_modes(cgv::render::context& ctx)
{
	cgv::render::sphere_renderer& sr_mode = ref_sphere_renderer(ctx);
	sr_mode.set_render_style(sphere_style_lhand_modes);
	//sr_mode.set_position_array(ctx, );
	//sr_mode.set_color_array(ctx, );
	sr_mode.render(ctx, 0, 5);
}
///
void pointcloud_labeling_tool::render_a_handhold_arrow(cgv::render::context& ctx, rgb c, float r, unsigned hand) {
	if (hand_offset[hand].length() < 1e-6)
		return;
	
	float previous_scale = ars.length_scale;
	ars.length_scale = 1.0f;
	cgv::render::arrow_renderer& a_renderer = ref_arrow_renderer(ctx);
	a_renderer.set_render_style(ars);
	const vec3 arrow_origin = cgv::math::pose_position(controller_poses[hand]);
	const vec3 arrow_direction = hand_offset[hand];
	a_renderer.set_position_array(ctx, &arrow_origin, 1);
	a_renderer.set_color_array(ctx, &c, 1);
	a_renderer.set_direction_array(ctx, &arrow_direction, 1);
	a_renderer.render(ctx, 0, 1);
	ars.length_scale = previous_scale;
}

void pointcloud_labeling_tool::set_tool_hand(unsigned hand)
{
	point_selection_hand = hand;
	curr_offset_rhand = hand_offset[hand];
	const mat3 hand_orientation = cgv::math::pose_orientation(controller_poses[hand]);
	const vec3 hand_position = cgv::math::pose_position(controller_poses[hand]);

	// PLANE
	plane_box_rhand = box3(vec3(-0.001f, -1.f, -1.f), vec3(0.001f, 1.f, 1.f));
	plane_box_rhand.translate(hand_position + curr_offset_rhand);
	plane_orientation_rhand = hand_orientation;
	// CUBOID
	const float cube_height = cube_rhand_flat ? cube_length * 0.125f : cube_length;
	cube_rhand = box3(vec3(-cube_length, -cube_height, -cube_length), vec3(cube_length, cube_height, cube_length));
	cube_orientation_rhand = hand_orientation;
	// CONE
	cone_orientation_rhand = hand_orientation;
	// CYLINDER is sideways (paint roller): -90deg around Y so the shader's +Z becomes the controller's +X
	cylinder_orientation_rhand = hand_orientation;
	quat z_to_x_rot(vec3(0, 1, 0), -(float)HALF_PI);
	cylinder_orientation_rhand *= z_to_x_rot;
}

bool pointcloud_labeling_tool::hand_carries_tool(int hand) const
{
	return hand == 1 || (hand == 0 && is_labeling_mode(interaction_mode));
}

void pointcloud_labeling_tool::move_tracking_origin(int hand, int direction)
{
	c_pos = vr_view_ptr->get_tracking_origin();
	const mat3 hand_orientation = cgv::math::pose_orientation(controller_poses[hand]);
	p.position = hand_orientation * vec3(0.0f, 0.0f, -direction * 1.0f) * 0.1f + c_pos;
	p.color = rgb(1.0, 0.0, 0.0);
	p.radius = 0.15f;
	vr_view_ptr->set_tracking_origin(p.position);
}

bool pointcloud_labeling_tool::tablet_hand_allowed(int hand) const
{
	if (!hand_carries_tool(hand))
		return false;
	// the palette sits on the left wrist unless it floats or is locked in place
	if (hand == (int)palette_hand && palette_position != (int)PalettePosition::HEAD_SIDES && !palette_lock_side_panels)
		return false;
	return true;
}

// step_width = 0.05
void add_left_sidebar(vrui::palette& palette, double toolbar_gap = -0.013, double step_width = 0.10) {
	int initial_offset_mult = -5;
	{// add select label to left toolbar
		auto id = palette.add_object(vrui::PaletteObject::PO_SPHERE, vec3(-3.0 * step_width + toolbar_gap, 0.1, initial_offset_mult++ * step_width), rgba(0.501028, 0.51219, 0.540788, 1), vrui::POG_LEFT_TOOLBAR);
		palette.set_label_text(id, "add select");
		//function for select label
		static point_label_brush selection_brush(make_label(0, point_label_group::SELECTED_BIT), point_label_operation::OR, selection_shape::SS_NONE);
		palette.set_object_data(id, &selection_brush);
	}
	{// add protect label to left toolbar
		auto id = palette.add_object(vrui::PaletteObject::PO_SPHERE, vec3(-3.0 * step_width + toolbar_gap, 0.1, initial_offset_mult++ * step_width), rgba(0.501028, 0.51219, 0.540788, 1), vrui::POG_LEFT_TOOLBAR);
		palette.set_label_text(id, "add protected");
		//function for select label
		static point_label_brush selection_brush(make_label(0, point_label_group::PROTECTED_BIT), point_label_operation::OR, selection_shape::SS_NONE);
		selection_brush.set_group_override((uint32_t)point_label_group::GROUP_MASK, 0);
		palette.set_object_data(id, &selection_brush);
	}
	uint32_t to_clear = (uint32_t)point_label_group::SELECTED_BIT | (uint32_t)point_label_group::PROTECTED_BIT;
	{// add clear select label to left toolbar
		auto id = palette.add_object(vrui::PaletteObject::PO_SPHERE, vec3(-3.0 * step_width + toolbar_gap, 0.1, initial_offset_mult++ * step_width), rgba(0.501028, 0.51219, 0.540788, 1), vrui::POG_LEFT_TOOLBAR);
		palette.set_label_text(id, "clear select\nprotected");
		//function for select label
		static point_label_brush selection_brush(~make_label(0, to_clear), point_label_operation::AND, selection_shape::SS_NONE);
		selection_brush.set_group_override((uint32_t)point_label_group::GROUP_MASK, 0);
		palette.set_object_data(id, &selection_brush);
	}
	{// add clear all
		auto id = palette.add_object(vrui::PaletteObject::PO_SPHERE, vec3(-3.0 * step_width + toolbar_gap, 0.1, initial_offset_mult++ * step_width), rgba(0.501028, 0.51219, 0.540788, 1), vrui::POG_LEFT_TOOLBAR);
		palette.set_label_text(id, "clear all\nselect/protected");
		//clear select and protected bits
		static point_label_brush selection_brush(~make_label(0, to_clear), point_label_operation::AND, selection_shape::SS_ALL);
		selection_brush.set_group_override((uint32_t)point_label_group::GROUP_MASK, 0);
		palette.set_object_data(id, &selection_brush);
	}
}

/// (left vr controller) render the palette(choosing a label),left bar(copy_paste), and top bar(selection primitive)
void pointcloud_labeling_tool::build_palette()
{
	// hard written color mapping, accessible form the shaders as shader storage buffer 
	PALETTE_COLOR_MAPPING.push_back(rgba(0.885186, 0.349231, 0.384895, 1));
	PALETTE_COLOR_MAPPING.push_back(rgba(0.501028, 0.51219, 0.540788, 1));
	//first label begins here
	PALETTE_COLOR_MAPPING.push_back(rgba(0.839713, 0.841112, 0.994662, 1));
	PALETTE_COLOR_MAPPING.push_back(rgba(0.622861, 0.963362, 0.480849, 1));
	PALETTE_COLOR_MAPPING.push_back(rgba(0.49487, 0.697245, 0.131001, 1));

	PALETTE_COLOR_MAPPING.push_back(rgba(0.548528, 0.51043, 0.207098, 1));
	PALETTE_COLOR_MAPPING.push_back(rgba(0.9294, 0.30196, 0.23137, 1));
	PALETTE_COLOR_MAPPING.push_back(rgba(0.38539, 0.212664, 0.725346, 1));
	PALETTE_COLOR_MAPPING.push_back(rgba(0.467858, 0.268185, 0.132797, 1));
	PALETTE_COLOR_MAPPING.push_back(rgba(0.679565, 0.246351, 0.739634, 1));

	PALETTE_COLOR_MAPPING.push_back(rgba(0.814578, 0.681682, 0.538812, 1));
	PALETTE_COLOR_MAPPING.push_back(rgba(0.779218, 0.928787, 0.738428, 1));
	PALETTE_COLOR_MAPPING.push_back(rgba(0.735197, 0.348423, 0.826778, 1));
	PALETTE_COLOR_MAPPING.push_back(rgba(0.689588, 0.102537, 0.711732, 1));
	PALETTE_COLOR_MAPPING.push_back(rgba(0.187419, 0.234203, 0.141554, 1));

	PALETTE_COLOR_MAPPING.push_back(rgba(0.946067, 0.555361, 0.838757, 1));
	PALETTE_COLOR_MAPPING.push_back(rgba(0.616379, 0.96377, 0.796525, 1));
	PALETTE_COLOR_MAPPING.push_back(rgba(0.626741, 0.889082, 0.406347, 1));
	PALETTE_COLOR_MAPPING.push_back(rgba(0.115997, 0.301431, 0.827358, 1));
	PALETTE_COLOR_MAPPING.push_back(rgba(0.329586, 0.839121, 0.77614, 1));

	PALETTE_COLOR_MAPPING.push_back(rgba(0.81568, 0.146095, 0.788965, 1));
	PALETTE_COLOR_MAPPING.push_back(rgba(0.54153, 0.9552, 0.787375, 1));
	PALETTE_COLOR_MAPPING.push_back(rgba(0.901813, 0.4714, 0.729169, 1));
	PALETTE_COLOR_MAPPING.push_back(rgba(0.224762, 0.242252, 0.592494, 1));
	PALETTE_COLOR_MAPPING.push_back(rgba(0.30714, 0.234365, 0.785558, 1));
	//reserve colors
	/*
	PALETTE_COLOR_MAPPING.push_back(rgba(0.289188, 0.443403, 0.213307, 1));
	*/

	
	//palette picking function
	std::function<void(picked_object)> palette_picking_func = [this](picked_object po) {
		// buttons are pressed with the right trigger (tablet_press), so no debounce is needed
		static constexpr int num_interactive_palette_slots = 25;
		int ix = po.id();
		flash_button_icon(ix);
		if (ix == palette.get_mode_indicator_id()) {
			set_mode_dropdown_open(!mode_dropdown_open);
			return;
		}
		const int target_mode = palette.mode_option_of(ix);
		if (target_mode >= 0) {
			set_mode_dropdown_open(false);
			if (!select_interaction_mode(target_mode))
				palette_click_rejected = true;
			return;
		}
		if (mode_dropdown_open)
			set_mode_dropdown_open(false);
		paste_pointcloud_follow_controller = false;
		const int mode_button = palette.mode_button_of(ix);
		if (mode_button >= 0) {
			handle_mode_menu_button(mode_button);
			return;
		}

		switch (po.object_group()) {
		case vrui::POG_NONE: { // it's one of the 25 spheres from the center
			if (ix < 0 || ix >= num_interactive_palette_slots)
				break;
			picked_sphere_index = ix;
			point_selection_group_mask = default_point_selection_group_mask;
			point_selection_exclude_group_mask = default_point_selection_exclude_group_mask;

			switch (ix) {
			case 0: //special label for deleted points
				picked_semantic_id = 0;
				picked_label = make_label(0, point_label_group::DELETED);
				picked_label_operation = point_label_operation::REPLACE;
				point_selection_color = PALETTE_COLOR_MAPPING[0];
				cp_sync_session_label();
				break;
			case 1: //default label (clear / unannotated)
				picked_semantic_id = 0;
				picked_label = make_label(0, point_label_group::VISIBLE);
				picked_label_operation = point_label_operation::REPLACE;
				point_selection_color = default_point_selection_color;
				cp_sync_session_label();
				break;
			default:
			{
				picked_semantic_id = ix - 1;
				picked_label_operation = point_label_operation::REPLACE;
				point_selection_color = ix < PALETTE_COLOR_MAPPING.size() ? PALETTE_COLOR_MAPPING[ix] : default_point_selection_color;
				// Compute label with instance encoding; this also re-tags an active CP session
				// with the new label and schedules a preview refresh.
				recompute_instance_label();
			}
			}
			break;
		}
		case vrui::POG_TOP_TOOLBAR: {
			//this is the top bar of the Palette on left controller
			int i = po.position_in_group();
			if (i < 5) {
				// Map toolbar position to selection_shape: 0=sphere, 1=plane, 2=cuboid, 3=cone, 4=cylinder
				static const selection_shape shape_map[] = { SS_SPHERE, SS_PLANE, SS_CUBOID, SS_CONE, SS_CYLINDER };
				point_selection_shape = shape_map[i];
				point_editing_tool = pallete_tool::PT_BRUSH;
			}
			update_controller_labels(); //need to update grip label since editing tool may have changed
			break;
		}
		case vrui::POG_LEFT_TOOLBAR: {
			int pos = po.position_in_group();

			// +/- step on the selected shape, returns false if the size is already at its minimum
			static constexpr float palette_size_step = 0.005f;
			auto adjust_palette_size = [this](float delta) {
				static constexpr float min_size = 0.005f;
				switch (point_selection_shape) {
				case SS_SPHERE: {
					const float v = std::max(min_size, sphere_style_rhand.radius + delta);
					if (v == sphere_style_rhand.radius) return false;
					sphere_style_rhand.radius = v;
					return true;
				}
				case SS_CUBOID: {
					const float v = std::max(min_size, cube_length + delta);
					if (v == cube_length) return false;
					cube_length = v;
					cube_rhand = box3(vec3(-cube_length, -cube_length, -cube_length), vec3(cube_length, cube_length, cube_length));
					return true;
				}
				case SS_CONE: {
					const float v = std::max(min_size, cone_height + delta);
					if (v == cone_height) return false;
					cone_height = v;
					return true;
				}
				case SS_CYLINDER: {
					const float v = std::max(min_size, cylinder_radius + delta);
					if (v == cylinder_radius) return false;
					cylinder_radius = v;
					cylinder_height = v * 3.0f;
					return true;
				}
				default:
					return false;
				}
			};
			// current CP parameter value, used to detect the lower limit
			auto cp_selected_value = [this]() -> float {
				switch (cp_selected_param) {
				case 0: return cp_Omega_max;
				case 1: return cp_alpha_p;
				case 2: return cp_alpha_n;
				default: return cp_alpha_c;
				}
			};

			// Bottom main menu: works in every interaction mode
			if (pos == vrui::label_palette::first_toggle_position) {
				// bottom panel, left button: show/hide the left panel (colours / left mode menu)
				palette_show_colour_panel = !palette_show_colour_panel;
				refresh_palette_panel_visibility();
				update_member(&palette_show_colour_panel);
				break;
			}
			if (pos == vrui::label_palette::first_toggle_position + 1) {
				// bottom panel, middle button: lock/unlock the side panels in world space
				palette_lock_side_panels = !palette_lock_side_panels;
				apply_palette_lock();
				update_member(&palette_lock_side_panels);
				break;
			}
			if (pos == vrui::label_palette::first_toggle_position + 2) {
				// bottom panel, right button: show/hide the right panel (functions / right mode menu)
				palette_show_function_panel = !palette_show_function_panel;
				refresh_palette_panel_visibility();
				update_member(&palette_show_function_panel);
				break;
			}
			if (pos == vrui::label_palette::first_toggle_position + 3) {
				// bottom panel, upper middle button: switch between the flat palette held by
				// the controller and the two floating panels in front of the view
				set_palette_mode(palette_position == (int)PalettePosition::HEAD_SIDES
					? (int)PalettePosition::LEFTHAND
					: (int)PalettePosition::HEAD_SIDES);
				break;
			}
			if (pos == vrui::label_palette::first_toggle_position + 4) {
				// central menu, top right: allow / forbid painting over already labeled points
				protect_labeled_points = !protect_labeled_points;
				if (point_server_ptr)
					point_server_ptr->set_protect_labeled_points(protect_labeled_points);
				refresh_dynamic_button_icons();
				update_member(&protect_labeled_points);
				break;
			}
			if (pos == vrui::label_palette::first_toggle_position + 5) {
				// central menu, top middle: show / hide controller button labels and guidance texts
				show_tips = !show_tips;
				refresh_dynamic_button_icons();
				break;
			}

			// Right-side shortcut buttons, only active in labeling modes
			if (!is_labeling_mode(interaction_mode))
				break;

			// Paint mode (LABELING) exclusive buttons: rows 1 and 2
			if ((InteractionMode)interaction_mode == InteractionMode::LABELING) {
				if (pos == 0) {
					// +SIZE
					if (!adjust_palette_size(palette_size_step))
						palette_click_rejected = true;
				} else if (pos == 1) {
					// -SIZE
					if (!adjust_palette_size(-palette_size_step))
						palette_click_rejected = true;
				} else if (pos == 2) {
					// IN: set inpaint mode directly
					painter_outpaint_mode = false;
					if (painter_mode_label_id != (uint32_t)-1) {
						text_labels.update_label_text(painter_mode_label_id, "Mode: INPAINT");
						text_labels.place_label(painter_mode_label_id, vec3(-0.06, 0.0, -0.02), tool_label_ori, CS_LEFT_CONTROLLER, LA_RIGHT, tool_label_scale);
					}
					update_controller_labels();
				} else if (pos == 3) {
					// OUT: set outpaint mode directly
					painter_outpaint_mode = true;
					if (painter_mode_label_id != (uint32_t)-1) {
						text_labels.update_label_text(painter_mode_label_id, "Mode: OUTPAINT");
						text_labels.place_label(painter_mode_label_id, vec3(-0.06, 0.0, -0.02), tool_label_ori, CS_LEFT_CONTROLLER, LA_RIGHT, tool_label_scale);
					}
					update_controller_labels();
				} else if (pos == 10) {
					// COMMIT: confirm the painting session (mirrors right stick click in LABELING)
					if (!painter_commit())
						palette_click_rejected = true; // nothing to commit
				} else if (pos == 11) {
					// CANCEL: revert the painting session (mirrors left stick click in LABELING)
					if (!painter_cancel())
						palette_click_rejected = true; // nothing to cancel
				}
			}

			// Sculpt mode (LABELING_2) exclusive buttons: rows 1-2 (+SZ/-SZ/IN/OUT) and row 6 (COMMIT/CANCEL)
			if ((InteractionMode)interaction_mode == InteractionMode::LABELING_2) {
				if (pos == 0) {
					// +SIZE
					if (!adjust_palette_size(palette_size_step))
						palette_click_rejected = true;
				} else if (pos == 1) {
					// -SIZE
					if (!adjust_palette_size(-palette_size_step))
						palette_click_rejected = true;
				} else if (pos == 2) {
					// IN: set incrop mode directly
					sculpt_incrop_mode = true;
					if (sculpt_mode_label_id != (uint32_t)-1) {
						text_labels.update_label_text(sculpt_mode_label_id, "Mode: INCROP");
						text_labels.place_label(sculpt_mode_label_id, vec3(-0.06, 0.0, -0.02), tool_label_ori, CS_LEFT_CONTROLLER, LA_RIGHT, tool_label_scale);
					}
					update_controller_labels();
				} else if (pos == 3) {
					// OUT: set outcrop mode directly
					sculpt_incrop_mode = false;
					if (sculpt_mode_label_id != (uint32_t)-1) {
						text_labels.update_label_text(sculpt_mode_label_id, "Mode: OUTCROP");
						text_labels.place_label(sculpt_mode_label_id, vec3(-0.06, 0.0, -0.02), tool_label_ori, CS_LEFT_CONTROLLER, LA_RIGHT, tool_label_scale);
					}
					update_controller_labels();
				} else if (pos == 10) {
					// COMMIT: confirm sculpt label (mirrors right stick click in LABELING_2)
					if (point_editing_tool == pallete_tool::PT_BRUSH && sculpt_marker_applied) {
						if (!check_instance_constraint()) {
							palette_click_rejected = true;
							if (instance_warning_label_id != (uint32_t)-1) {
								text_labels.show_label(instance_warning_label_id);
								instance_warning_hide_time = std::chrono::steady_clock::now() + std::chrono::seconds(3);
							}
						} else {
							point_server_ptr->ref_interaction_settings() = point_cloud_interaction_settings;
							point_server_ptr->label_all_points(picked_label, (GLint)point_label_group::VISIBLE, 0, point_label_operation::REPLACE);
							point_server_ptr->ref_interaction_settings().enable_history = false;
							GLint restore_visible = make_label(0, (uint32_t)point_label_group::VISIBLE);
							point_server_ptr->label_all_points(restore_visible, SCULPT_MARKER_BIT, 0, point_label_operation::OR);
							GLint clear_marker = ~make_label(0, (uint32_t)SCULPT_MARKER_BIT);
							point_server_ptr->label_all_points(clear_marker, (GLint)point_label_group::GROUP_MASK, 0, point_label_operation::AND);
							if (point_cloud_interaction_settings.enable_history) {
								history_ptr->add_rollback_operation();
								UndoEntry _he; _he.is_cp = false;
								unified_undo_stack.push_back(std::move(_he));
							}
							if (instance_counter > 0 && picked_semantic_id > 0)
								instance_to_semantic[instance_counter] = picked_semantic_id;
							sculpt_marker_applied = false;
							instance_counter++;
							recompute_instance_label();
						}
					} else {
						palette_click_rejected = true; // nothing to commit
					}
				} else if (pos == 11) {
					// CANCEL: discard sculpt session (mirrors left stick click in LABELING_2)
					if (point_editing_tool == pallete_tool::PT_BRUSH && sculpt_marker_applied) {
						point_server_ptr->ref_interaction_settings() = point_cloud_interaction_settings;
						point_server_ptr->ref_interaction_settings().enable_history = false;
						GLint restore_visible = make_label(0, (uint32_t)point_label_group::VISIBLE);
						point_server_ptr->label_all_points(restore_visible, SCULPT_MARKER_BIT, 0, point_label_operation::OR);
						GLint clear_marker = ~make_label(0, (uint32_t)SCULPT_MARKER_BIT);
						point_server_ptr->label_all_points(clear_marker, (GLint)point_label_group::GROUP_MASK, 0, point_label_operation::AND);
						if (point_cloud_interaction_settings.enable_history) {
							history_ptr->add_rollback_operation();
							UndoEntry _he; _he.is_cp = false;
							unified_undo_stack.push_back(std::move(_he));
						}
						sculpt_marker_applied = false;
					} else {
						palette_click_rejected = true; // nothing to cancel
					}
				}
			}

			// Control Points mode (LABELING_3) exclusive buttons: row 1 (+VAL/PARAM_TOGGLE/-VAL), row 2 (ADD P/DEL P), row 6 (COMMIT/CANCEL)
			if ((InteractionMode)interaction_mode == InteractionMode::LABELING_3) {
				if (pos == 0) {
					// +VALUE: increase selected CP parameter
					switch (cp_selected_param) {
					case 0: cp_Omega_max = std::max(10.f, std::round((cp_Omega_max + 10.f) / 10.f) * 10.f); break;
					case 1: cp_alpha_p = std::round((cp_alpha_p + 0.1f) * 10.f) / 10.f; break;
					case 2: cp_alpha_n = std::round((cp_alpha_n + 0.1f) * 10.f) / 10.f; break;
					case 3: cp_alpha_c = std::round((cp_alpha_c + 0.1f) * 10.f) / 10.f; break;
					}
					update_cp_params_label();
					if (cp_session_active && !cp_control_points.empty()) cp_request_preview_update();
				} else if (pos == 1) {
					// -VALUE: decrease selected CP parameter
					const float cp_before = cp_selected_value();
					switch (cp_selected_param) {
					case 0: cp_Omega_max = std::max(10.f, std::round((cp_Omega_max - 10.f) / 10.f) * 10.f); break;
					case 1: cp_alpha_p = std::max(0.f, std::round((cp_alpha_p - 0.1f) * 10.f) / 10.f); break;
					case 2: cp_alpha_n = std::max(0.f, std::round((cp_alpha_n - 0.1f) * 10.f) / 10.f); break;
					case 3: cp_alpha_c = std::max(0.f, std::round((cp_alpha_c - 0.1f) * 10.f) / 10.f); break;
					}
					if (cp_selected_value() == cp_before)
						palette_click_rejected = true;
					update_cp_params_label();
					if (cp_session_active && !cp_control_points.empty()) cp_request_preview_update();
				} else if (pos == 12) {
					// PARAM TOGGLE: cycle to next CP parameter
					cp_selected_param = (cp_selected_param + 1) % 4;
					update_cp_params_label(); // also updates palette button label
				} else if (pos == 2) {
					// ADD P: switch to additive CP placement mode
					cp_subtractive_mode = false;
					if (cp_mode_label_id != (uint32_t)-1) {
						text_labels.update_label_text(cp_mode_label_id, "Mode: ADD CP");
						text_labels.place_label(cp_mode_label_id, vec3(-0.06, 0.0, -0.02), tool_label_ori, CS_LEFT_CONTROLLER, LA_RIGHT, tool_label_scale);
					}
					update_controller_labels();
				} else if (pos == 3) {
					// DEL P: switch to subtractive CP deletion mode
					cp_subtractive_mode = true;
					if (cp_mode_label_id != (uint32_t)-1) {
						text_labels.update_label_text(cp_mode_label_id, "Mode: DEL CP");
						text_labels.place_label(cp_mode_label_id, vec3(-0.06, 0.0, -0.02), tool_label_ori, CS_LEFT_CONTROLLER, LA_RIGHT, tool_label_scale);
					}
					update_controller_labels();
				} else if (pos == 10) {
					// COMMIT: confirm CP session (mirrors right stick click in LABELING_3)
					if (!cp_control_points.empty()) {
						// flush a throttled preview update so the committed labels are up to date
						if (cp_preview_dirty)
							cp_update_preview();
						if (!check_instance_constraint()) {
							palette_click_rejected = true;
							if (instance_warning_label_id != (uint32_t)-1) {
								text_labels.show_label(instance_warning_label_id);
								instance_warning_hide_time = std::chrono::steady_clock::now() + std::chrono::seconds(3);
							}
						} else {
							if (instance_counter > 0 && picked_semantic_id > 0)
								instance_to_semantic[instance_counter] = picked_semantic_id;
							cp_control_points.clear();
							cp_session_active = false;
							cp_preview_labels.clear();
							{
								UndoEntry _e; _e.is_cp = true;
								_e.cpu_labels = std::move(cp_undo_buffer);
								unified_undo_stack.push_back(std::move(_e));
								cp_undo_buffer.clear();
							}
							cp_clear_rays();
							cp_preview_dirty = false;
							instance_counter++;
							recompute_instance_label();
							std::cout << "[CP] Palette COMMIT. Instance counter -> " << instance_counter << "\n";
						}
					} else {
						palette_click_rejected = true;
						std::cout << "[CP] Nothing to commit (no control points placed).\n";
					}
				} else if (pos == 11) {
					// CANCEL: discard CP session (mirrors left stick click in LABELING_3)
					cp_restore_labels(cp_undo_buffer);
					cp_control_points.clear();
					cp_session_active = false;
					cp_clear_rays();
					cp_preview_dirty = false;
					std::cout << "[CP] Palette CANCEL: all control points discarded.\n";
				}
			}

			// Common buttons for all labeling modes (rows 3-5)
			if (pos == 4) {
				// UNDO
				if (session_in_progress()) {
					palette_click_rejected = true;
					show_session_warning();
				}
				else {
					if (cp_undo_buffer.empty() && unified_undo_stack.empty())
						palette_click_rejected = true;
					rollback_last_operation(*get_context(), true);
				}
			}
			else if (pos == 5) {
				// SEM: switch to semantic color view
				show_instance_colors = false;
				if (instance_counter_label_id != (uint32_t)-1) {
					text_labels.update_label_text(instance_counter_label_id, "Instance: " + std::to_string(instance_counter));
					text_labels.place_label(instance_counter_label_id, left_tool_label_offset, tool_label_ori, CS_LEFT_CONTROLLER, LA_RIGHT, tool_label_scale);
				}
			}
			else if (pos == 6) {
				// INST: switch to instance color view
				show_instance_colors = true;
				if (instance_counter_label_id != (uint32_t)-1) {
					text_labels.update_label_text(instance_counter_label_id, "Instance: " + std::to_string(instance_counter) + " [VIS]");
					text_labels.place_label(instance_counter_label_id, left_tool_label_offset, tool_label_ori, CS_LEFT_CONTROLLER, LA_RIGHT, tool_label_scale);
				}
			}
			else if (pos == 7) {
				// +COUNT: increment instance counter
				instance_counter++;
				recompute_instance_label();
			}
			else if (pos == 9) {
				// -COUNT: decrement instance counter (min 0)
				if (instance_counter == 0)
					palette_click_rejected = true;
				instance_counter = std::max(0, instance_counter - 1);
				recompute_instance_label();
			}
			else if (pos == 8) {
				// instance display: not clickable, only signals with the error sound
				palette_click_rejected = true;
			}
			break;
		}
		}
	};
	
	//build palette
	palette.build(PALETTE_COLOR_MAPPING);
	{
		const std::string blank_image = resolve_button_icon("BLANK.png");
		palette.set_buttons_image_file(blank_image);

		const std::string plus_image   = resolve_button_icon("PLUS_BUTT.png");
		const std::string minus_image  = resolve_button_icon("MINUS_BUTT.png");
		const std::string undo_image   = resolve_button_icon("UNDO_BUTT.png");
		const std::string sem_image    = resolve_button_icon("SEM_BUTT.png");
		const std::string inst_image   = resolve_button_icon("INST_BUTT.png");
		const std::string accept_image = resolve_button_icon("ACCEPT_BUTT.png");
		const std::string cancel_image = resolve_button_icon("CANCEL_BUTT.png");

		// Enable icons on all shortcut buttons (rows 1-6).
		const int icon_positions[] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12 };
		for (int p : icon_positions) {
			int id = palette.get_shortcut_id(p);
			if (palette.object_id_is_valid(id))
				palette.set_object_uses_button_image(id, true);
		}

		// The panel toggles look like the function buttons; blank icon for now.
		for (int t = 0; t < vrui::label_palette::num_toggles; ++t) {
			int id = palette.get_toggle_id(t);
			if (palette.object_id_is_valid(id)) {
				palette.set_object_uses_button_image(id, true);
				palette.set_object_button_image_file(id, blank_image);
			}
		}

		// TELEPORT / CONFIG menu buttons: blank placeholder icons unless a dedicated one exists
		for (int b = 0; b < vrui::label_palette::MB_NUM; ++b) {
			int id = palette.get_mode_button_id(b);
			if (palette.object_id_is_valid(id)) {
				palette.set_object_uses_button_image(id, true);
				palette.set_object_button_image_file(id, blank_image);
			}
		}
		{
			using lp = vrui::label_palette;
			const std::pair<int, const char*> mode_icons[] = {
				{ lp::MB_TP_INSTANT,   "INSTANT_TELEPORT.png" },
				{ lp::MB_TP_SET_POINT, "SETPOINT_TELEPORT.png" },
				{ lp::MB_TP_NEXT_SP,   "NEXT_SETPOINT.png" },
				{ lp::MB_TP_PREV_SP,   "PRIOR_SETPOINT.png" },
				{ lp::MB_TP_CLEAR_SP,  "CLEAR_SETPOINTS.png" },
				{ lp::MB_TP_BG_UP,     "BG_BRIGHTER.png" },
				{ lp::MB_TP_BG_DOWN,   "BG_DARKER.png" },
				{ lp::MB_TP_GOTO_SP,   "GO_TO_SETPOINT.png" },
				{ lp::MB_TP_TABLE,     "GO_TO_TABLE.png" },
				{ lp::MB_CFG_VALUE_UP,   "PLUS_BUTT.png" },
				{ lp::MB_CFG_VALUE_DOWN, "MINUS_BUTT.png" },
				{ lp::MB_CFG_SIZE_UP,    "PLUS_PT.png" },
				{ lp::MB_CFG_SIZE_DOWN,  "MINUS_PT.png" },
				{ lp::MB_CFG_CLOD_TOOL,  "CLOD.png" },
				{ lp::MB_CFG_PROBE_TOOL, "PROBE.png" },
				{ lp::MB_CFG_APPLY,      "ACCEPT_BUTT.png" }
			};
			for (const auto& mi : mode_icons) {
				const int id = palette.get_mode_button_id(mi.first);
				if (palette.object_id_is_valid(id))
					palette.set_object_button_image_file(id, resolve_button_icon(mi.second));
			}
			// bottom panel: show left/right panel
			const std::pair<int, const char*> toggle_icons[] = {
				{ 0, "LEFT_MENU.png" }, { 2, "RIGHT_MENU.png" }
			};
			for (const auto& ti : toggle_icons) {
				const int id = palette.get_toggle_id(ti.first);
				if (palette.object_id_is_valid(id))
					palette.set_object_button_image_file(id, resolve_button_icon(ti.second));
			}
		}

		// Static icon mapping independent of interaction mode.
		{
			int id;
			id = palette.get_shortcut_id(4);  if (palette.object_id_is_valid(id)) palette.set_object_button_image_file(id, undo_image);
			id = palette.get_shortcut_id(5);  if (palette.object_id_is_valid(id)) palette.set_object_button_image_file(id, sem_image);
			id = palette.get_shortcut_id(6);  if (palette.object_id_is_valid(id)) palette.set_object_button_image_file(id, inst_image);
			id = palette.get_shortcut_id(7);  if (palette.object_id_is_valid(id)) palette.set_object_button_image_file(id, plus_image);
			id = palette.get_shortcut_id(8);  if (palette.object_id_is_valid(id)) palette.set_object_uses_button_image(id, false); // instance counter display, coloured instead of iconed
			id = palette.get_shortcut_id(9);  if (palette.object_id_is_valid(id)) palette.set_object_button_image_file(id, minus_image);
			id = palette.get_shortcut_id(10); if (palette.object_id_is_valid(id)) palette.set_object_button_image_file(id, accept_image);
			id = palette.get_shortcut_id(11); if (palette.object_id_is_valid(id)) palette.set_object_button_image_file(id, cancel_image);
			id = palette.get_shortcut_id(12); if (palette.object_id_is_valid(id)) palette.set_object_button_image_file(id, blank_image);
		}

		// icons that depend on a toggle state (CP parameter, palette lock, palette mode)
		palette.set_object_uses_button_image(palette.get_mode_indicator_id(), true);
		for (int k = 0; k < vrui::label_palette::num_mode_options; ++k) {
			const int id = palette.get_mode_option_id(k);
			static const char* option_icons[vrui::label_palette::num_mode_options] = {
				"TELEPORT_M.png", "PAINTER_M.png", "SCULPT_M.png", "POINTER_M.png", "CONFIG_M.png" };
			const std::string& path = resolve_button_icon(option_icons[k]);
			palette.set_object_uses_button_image(id, true);
			palette.set_object_button_image_file(id,
				cgv::utils::file::exists(path) ? path : resolve_button_icon("BLANK.png"));
		}
		{
			const int eq = palette.get_cp_equation_id();
			if (palette.object_id_is_valid(eq))
				palette.set_object_uses_button_image(eq, true);
		}
		refresh_dynamic_button_icons();
		palette.set_object_label_scale(palette.get_instance_display_id(), 0.4f);
		refresh_instance_button();
	}
	palette.set_function(palette_picking_func);

	static constexpr double toolbar_gap = -0.013;
	static double constexpr step_width = 0.10;
	//add toolbars to pallete
	// 
	// add top toolbar brushes


	std::vector<vrui::PaletteObject> top_bar_shapes = { PO_SPHERE, PO_PLANE, PO_CUBOID, PO_CONE, PO_CYLINDER };
	for (int i = 0; i < top_bar_shapes.size(); ++i) {
		auto id = palette.add_object(top_bar_shapes[i], vec3((i - 2.0) * step_width, 0.1, -6 * step_width + toolbar_gap), rgba(0.501028, 0.51219, 0.540788, 1), vrui::POG_TOP_TOOLBAR);
	}
	//This is for adding left copy-paste menu bar
	if (show_left_bar) {
		add_left_sidebar(palette, toolbar_gap, step_width);
		{// clipboard
			vec3 position = vec3(-3.0 * step_width + toolbar_gap, 0.1, -1 * step_width);
			auto id = palette.add_object(vrui::PaletteObject::PO_SPHERE_FRAME, position, rgba(0.501028, 0.51219, 0.540788, 1), vrui::POG_LEFT_TOOLBAR);
			palette.set_label_text(id, "clipboard");

			palette_clipboard_point_cloud_id = palette.add_pointcloud(nullptr, nullptr, 0, position, quat(1.f, 0.f, 0.f, 0.f));
			//function for select label
			//static point_label_brush selection_brush(~make_label(0, point_label_group::SELECTED_BIT), point_label_operation::AND, selection_shape::SS_NONE);
			//palette.set_object_data(id, &selection_brush);
		}
	}
	// position the palette and anchor its labels for the configured palette_position
	apply_palette_layout();
}

/// (right vr controller) render the palette(only the sphere selection primitive)
void pointcloud_labeling_tool::render_palette_sphere_on_rhand(cgv::render::context& ctx, const rgba& color) {
	glDisable(GL_CULL_FACE);
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	sphere_style_rhand.material.set_transparency(0.4);
	auto& sr = cgv::render::ref_sphere_renderer(ctx);
	sr.set_render_style(sphere_style_rhand);
	//sr.set_position_array(ctx, &(cgv::math::pose_position(controller_poses[point_selection_hand]) + curr_offset_rhand), 1);// picked_sphere_index changes in POSE event 
	sr.set_position_array(ctx, &(cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(sphere_style_rhand.radius)), 1);// picked_sphere_index changes in POSE event 
	sr.set_color_array(ctx, &color, 1);
	sr.render(ctx, 0, 1);
	glDisable(GL_BLEND);
}
///
void pointcloud_labeling_tool::set_palette_toolbar_visibilty(bool visibility)
{
	palette.set_top_toolbar_visibility(visibility);
}
/// (right vr controller) render the palette(only the cutting plane selection primitive)
void pointcloud_labeling_tool::render_palette_plane_on_rhand(cgv::render::context& ctx, const rgba& color) {
	glDisable(GL_CULL_FACE);
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	plane_style_rhand.material.set_transparency(0.4);
	auto& cuber = cgv::render::ref_box_renderer(ctx);
	
	cuber.set_render_style(plane_style_rhand);
	cuber.set_box_array(ctx, &plane_box_rhand,1);
	cuber.set_rotation_array(ctx, &plane_orientation_rhand,1);
	cuber.set_color_array(ctx, &color, 1);
	cuber.render(ctx, 0, 1);
	glDisable(GL_BLEND);
}
/// (right vr controller) render the palette(only the cube selection primitive)
void pointcloud_labeling_tool::render_palette_cube_on_rhand(cgv::render::context& ctx, const rgba& color) {
	glDisable(GL_CULL_FACE);
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	cube_style_rhand.material.set_transparency(0.4);
	auto& cuber = cgv::render::ref_box_renderer(ctx);
	
	cuber.set_render_style(cube_style_rhand);
	cuber.set_box_array(ctx, &cube_rhand,1);
	auto& box_extent = cube_style_rhand.default_extent;
	vec3 cube_position = cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(cube_rhand.get_extent().z()*0.5f);
	cuber.set_translation_array(ctx, &cube_position,1);
	cuber.set_rotation_array(ctx, &cube_orientation_rhand,1);
			
	cuber.set_color_array(ctx, &color, 1); // gray means out of range 
	cuber.render(ctx, 0, 1);
	glDisable(GL_BLEND);
}
/// (right vr controller) render the palette (cone selection primitive)
void pointcloud_labeling_tool::render_palette_cone_on_rhand(cgv::render::context& ctx, const rgba& color) {
	glDisable(GL_CULL_FACE);
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	auto& cr = cgv::render::ref_cone_renderer(ctx);
	cone_style_rhand.material.set_transparency(0.4);
	cr.set_render_style(cone_style_rhand);
	// Cone: base (circle) at controller pointer tip, narrows outward to apex
	vec3 base_pos = cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(0.0f);
	vec3 local_z(0, 0, -1); // -Z is outward from the hand
	cone_orientation_rhand.rotate(local_z);
	vec3 apex_pos = base_pos + local_z * cone_height;
	// cone_renderer: base has radius = height/4 (pointy cone), apex has 0
	std::array<vec3, 2> P = { base_pos, apex_pos };
	std::array<float, 2> R = { cone_height * 0.25f, 0.0f }; // base radius=height/4 (diameter=height/2), tip=0
	rgba col(color.R(), color.G(), color.B(), 0.4f);
	std::array<rgba, 2> C = { col, col };
	cr.set_position_array(ctx, P.data(), 2);
	cr.set_radius_array(ctx, R.data(), 2);
	cr.set_color_array(ctx, C.data(), 2);
	cr.render(ctx, 0, 2);
	glDisable(GL_BLEND);
}
/// (right vr controller) render the palette (cylinder selection primitive, sideways like paint roller)
void pointcloud_labeling_tool::render_palette_cylinder_on_rhand(cgv::render::context& ctx, const rgba& color) {
	glDisable(GL_CULL_FACE);
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	auto& cr = cgv::render::ref_cone_renderer(ctx);
	cylinder_style_rhand.material.set_transparency(0.4);
	cr.set_render_style(cylinder_style_rhand);
	// Cylinder: nearest surface (shell) at pointer tip, offset center outward by radius
	vec3 center_pos = cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(cylinder_radius);
	// The cylinder axis is along local X of the controller (sideways, like a paint roller)
	vec3 local_x(1, 0, 0);
	quat controller_ori = cgv::math::pose_orientation(controller_poses[point_selection_hand]);
	controller_ori.rotate(local_x);
	vec3 left_pos = center_pos - local_x * (cylinder_height * 0.5f);
	vec3 right_pos = center_pos + local_x * (cylinder_height * 0.5f);
	// cone_renderer with equal radii = cylinder
	std::array<vec3, 2> P = { left_pos, right_pos };
	std::array<float, 2> R = { cylinder_radius, cylinder_radius };
	rgba col(color.R(), color.G(), color.B(), 0.4f);
	std::array<rgba, 2> C = { col, col };
	cr.set_position_array(ctx, P.data(), 2);
	cr.set_radius_array(ctx, R.data(), 2);
	cr.set_color_array(ctx, C.data(), 2);
	cr.render(ctx, 0, 2);
	glDisable(GL_BLEND);
}

bool pointcloud_labeling_tool::is_palette_activation_pose() const
{
	// A head anchored palette is not held by a controller, so the wrist orientation gate
	// does not apply to it.
	if (palette_position == (int)PalettePosition::HEAD_SIDES)
		return true;
	// While locked the hand mounted palette is detached from the controller as well, so the
	// wrist would otherwise blink it away.
	if (palette_lock_side_panels)
		return true;
	if (!palette_pose_gate_enabled)
		return true;
	if (!vr_view_ptr || !vr_view_ptr->get_current_vr_state())
		return false;
	if (vr_view_ptr->get_current_vr_state()->controller[palette_hand].status != vr::VRS_TRACKED)
		return false;

	// Convert world axes into controller-local coordinates.
	const quat q = cgv::math::pose_orientation(controller_poses[palette_hand]);
	quat q_inv = q.conj();
	vec3 local_up(0.0f, 0.0f, 1.0f);
	q_inv.rotate(local_up);
	vec3 local_forward(0.0f, 1.0f, 0.0f);
	q_inv.rotate(local_forward);

	// Signed Euler-like angles used for gating.
	const float yaw_deg = (float)cgv::math::rad2deg(std::atan2((double)local_forward.x(), (double)-local_forward.z()));
	const float pitch_deg = (float)cgv::math::rad2deg(std::atan2((double)local_up.z(), (double)local_up.y()));
	const float roll_deg = (float)cgv::math::rad2deg(std::atan2((double)local_up.x(), (double)local_up.y()));

	return
		yaw_deg >= palette_yaw_lower_limit_deg && yaw_deg <= palette_yaw_upper_limit_deg &&
		pitch_deg >= palette_pitch_lower_limit_deg && pitch_deg <= palette_pitch_upper_limit_deg &&
		roll_deg >= palette_roll_lower_limit_deg && roll_deg <= palette_roll_upper_limit_deg;
}

/// Transform that turns the palettes local xz "tray" layout into an upright panel:
/// local +x stays right, local +y (the tray normal) points towards the viewer and
/// local -z becomes up, so rows further back in the tray appear higher on the panel.
static cgv::mat3 palette_upright_rotation()
{
	cgv::mat3 upright;
	upright.set_col(0, cgv::vec3(1.f, 0.f, 0.f));
	upright.set_col(1, cgv::vec3(0.f, 0.f, 1.f));
	upright.set_col(2, cgv::vec3(0.f, -1.f, 0.f));
	return upright;
}

/// rotation about the world up axis
static cgv::mat3 palette_yaw_rotation(float yaw_rad)
{
	const float c = std::cos(yaw_rad), s = std::sin(yaw_rad);
	cgv::mat3 r;
	r.set_col(0, cgv::vec3(c, 0.f, -s));
	r.set_col(1, cgv::vec3(0.f, 1.f, 0.f));
	r.set_col(2, cgv::vec3(s, 0.f, c));
	return r;
}

/// rotation about the horizontal (right) axis; positive values tip the panel normal downwards
static cgv::mat3 palette_pitch_rotation(float pitch_rad)
{
	const float c = std::cos(pitch_rad), s = std::sin(pitch_rad);
	cgv::mat3 r;
	r.set_col(0, cgv::vec3(1.f, 0.f, 0.f));
	r.set_col(1, cgv::vec3(0.f, c, s));
	r.set_col(2, cgv::vec3(0.f, -s, c));
	return r;
}

void pointcloud_labeling_tool::update_palette_anchor()
{
	// The bottom toggle panel lives in this frame in every palette mode, so the filter has to
	// keep running even while the colour/function panels ride on the controller.
	const vr::vr_kit_state* state_ptr = vr_view_ptr ? vr_view_ptr->get_current_vr_state() : nullptr;
	if (!state_ptr || state_ptr->hmd.status != vr::VRS_TRACKED)
		return;

	// Only the heading of the head is followed. Pitch and roll are deliberately ignored so
	// looking up/down or tilting does not move the panels.
	// palette_yaw_rotation(y) maps the reference forward (0,0,-1) to (-sin y, 0, -cos y),
	// so the heading that reproduces the current forward vector is atan2(-fx, -fz).
	const vec3 forward = -cgv::math::pose_orientation(hmd_pose34).col(2);
	const float target_yaw = std::atan2(-forward.x(), -forward.z());
	const vec3 target_position = cgv::math::pose_position(hmd_pose34);

	const auto now = std::chrono::steady_clock::now();
	if (!palette_follow_yaw_valid) {
		palette_follow_yaw = target_yaw;
		palette_follow_position = target_position;
		palette_follow_yaw_valid = true;
		palette_follow_last_update = now;
		return;
	}

	float dt = (float)std::chrono::duration<double>(now - palette_follow_last_update).count();
	palette_follow_last_update = now;
	dt = std::min(std::max(dt, 0.f), 0.25f); // ignore hitches so the panel cannot jump

	// exponential approach; palette_follow_time is the time constant of the lag
	const float alpha = (palette_follow_time > 1e-3f)
		? (1.f - std::exp(-dt / palette_follow_time))
		: 1.f;

	// interpolate along the shortest arc so crossing +-180 degrees does not spin the panel
	float delta = target_yaw - palette_follow_yaw;
	while (delta > (float)M_PI) delta -= 2.f * (float)M_PI;
	while (delta < -(float)M_PI) delta += 2.f * (float)M_PI;

	// Dead zone: turning the head inside it leaves the panels untouched. Only the part of the
	// rotation beyond the dead zone is followed, so the panels always trail the head by exactly
	// the dead zone angle once it is exceeded.
	const float deadband = std::abs(cgv::math::deg2rad(palette_follow_deadband_deg));
	float excess = 0.f;
	if (delta > deadband)
		excess = delta - deadband;
	else if (delta < -deadband)
		excess = delta + deadband;
	palette_follow_yaw += alpha * excess;

	palette_follow_position += alpha * (target_position - palette_follow_position);
}

cgv::mat34 pointcloud_labeling_tool::head_palette_anchor() const
{
	// Yaw-only frame that follows the users heading and position but stays upright regardless
	// of where the head is looking. The bottom toggle panel always lives in this frame.
	if (!palette_follow_yaw_valid)
		return controller_poses[palette_hand];
	return cgv::math::pose_construct(palette_yaw_rotation(palette_follow_yaw), palette_follow_position);
}

cgv::mat34 pointcloud_labeling_tool::live_palette_anchor() const
{
	// Hand mounted modes ride on the controller, the floating mode uses the head anchor.
	if (palette_position != (int)PalettePosition::HEAD_SIDES)
		return controller_poses[palette_hand];
	return head_palette_anchor();
}

cgv::mat34 pointcloud_labeling_tool::current_palette_pose() const
{
	// While locked the palette is drawn in the frame captured when the lock was engaged, which
	// leaves it standing still in the world. This works the same way in both palette modes.
	if (palette_lock_side_panels)
		return palette_locked_anchor;

	return live_palette_anchor();
}

void pointcloud_labeling_tool::update_panel_followers()
{
	if (palette_follow_object_ids.empty())
		return;

	// The whole palette is drawn with a single pose, so the bottom panel - which is placed in
	// the head anchor frame - has to be expressed in the rendered frame:
	// rendered^-1 * head_anchor * placement_in_head_anchor.
	const mat34 base = current_palette_pose();
	const mat34 live = head_palette_anchor();
	const mat3 base_inverse = cgv::math::transpose(cgv::math::pose_orientation(base));
	const mat3 relative_rotation = base_inverse * cgv::math::pose_orientation(live);
	const vec3 relative_position = base_inverse * (cgv::math::pose_position(live) - cgv::math::pose_position(base));
	const mat34 relative = cgv::math::pose_construct(relative_rotation, relative_position);

	// skip the work (and the palette rebuild it triggers) while nothing moves
	if (palette_last_follow_rel_valid) {
		float max_difference = 0.f;
		for (unsigned c = 0; c < 4; ++c)
			for (unsigned r = 0; r < 3; ++r)
				max_difference = std::max(max_difference, std::abs(relative(r, c) - palette_last_follow_rel(r, c)));
		if (max_difference < 1e-4f)
			return;
	}
	palette_last_follow_rel = relative;
	palette_last_follow_rel_valid = true;

	for (size_t i = 0; i < palette_follow_object_ids.size(); ++i) {
		const vec3 position = relative_rotation * palette_follow_object_pos[i] + relative_position;
		const mat3 rotation = relative_rotation * palette_follow_object_rot[i].get_matrix();
		palette.set_object_placement(palette_follow_object_ids[i], position, quat(rotation));
	}
}

const std::string& pointcloud_labeling_tool::resolve_button_icon(const std::string& file_name)
{
	auto it = button_icon_paths.find(file_name);
	if (it != button_icon_paths.end())
		return it->second;
	std::string p = cgv::base::find_data_file("buttons_images/" + file_name, "MD", QUOTE_SYMBOL_VALUE(INPUT_DIR));
	if (p.empty())
		p = cgv::base::find_data_file("Immersive_labeling_pc/buttons_images/" + file_name, "MD", QUOTE_SYMBOL_VALUE(INPUT_DIR));
	if (p.empty())
		p = "buttons_images/" + file_name;
	return button_icon_paths.emplace(file_name, p).first->second;
}

void pointcloud_labeling_tool::refresh_dynamic_button_icons()
{
	// CP parameter cycle button (shortcut 12): one icon per selectable parameter
	static const char* cp_param_icons[4] = {
		"CP_MAX_ICON.png",    // 0: Omega_max
		"CP_POS_ICON.png",    // 1: alpha_p
		"CP_NORMAL_ICON.png", // 2: alpha_n
		"CP_COL_ICON.png"     // 3: alpha_c
	};
	int id = palette.get_shortcut_id(12);
	if (palette.object_id_is_valid(id) && cp_selected_param >= 0 && cp_selected_param < 4)
		palette.set_object_button_image_file(id, resolve_button_icon(cp_param_icons[cp_selected_param]));

	// CP equation: highlights the selected parameter, falls back to the plain equation image
	id = palette.get_cp_equation_id();
	if (palette.object_id_is_valid(id)) {
		static const char* cp_equation_icons[4] = {
			"CP_EQUATION_OMEGA.png", "CP_EQUATION_ALPHA_P.png", "CP_EQUATION_ALPHA_N.png", "CP_EQUATION_ALPHA_C.png" };
		const char* file = (cp_selected_param >= 0 && cp_selected_param < 4) ? cp_equation_icons[cp_selected_param] : "CP_EQUATION.png";
		const std::string& path = resolve_button_icon(file);
		palette.set_object_button_image_file(id,
			cgv::utils::file::exists(path) ? path : resolve_button_icon("CP_EQUATION.png"));
	}

	// bottom panel, middle button: shows whether the palette is locked in world space
	id = palette.get_toggle_id(1);
	if (palette.object_id_is_valid(id))
		palette.set_object_button_image_file(id,
			resolve_button_icon(palette_lock_side_panels ? "LOCK_BUTT.png" : "UNLOCK_BUTT.png"));

	// bottom panel, upper middle button: shows the active palette mode
	id = palette.get_toggle_id(3);
	if (palette.object_id_is_valid(id))
		palette.set_object_button_image_file(id,
			resolve_button_icon(palette_position == (int)PalettePosition::HEAD_SIDES
				? "FLOAT_BUTT.png" : "PALETTE_BUTT.png"));

	// central menu, top left: image of the active interaction mode (BLANK until the file exists)
	id = palette.get_mode_indicator_id();
	if (palette.object_id_is_valid(id)) {
		static const char* mode_icons[] = {
			"TELEPORT_M.png", "PAINTER_M.png", "SCULPT_M.png", "POINTER_M.png", "CONFIG_M.png" };
		const char* file = (interaction_mode >= 0 && interaction_mode < 5) ? mode_icons[interaction_mode] : "BLANK.png";
		const std::string& path = resolve_button_icon(file);
		palette.set_object_button_image_file(id,
			cgv::utils::file::exists(path) ? path : resolve_button_icon("BLANK.png"));
	}

	// central menu, top row: icon shows the active overpaint option
	id = palette.get_toggle_id(4);
	if (palette.object_id_is_valid(id)) {
		const std::string& path = resolve_button_icon(protect_labeled_points ? "NO_PAINT_OVER.png" : "YES_PAINT_OVER.png");
		palette.set_object_button_image_file(id,
			cgv::utils::file::exists(path) ? path : resolve_button_icon("BLANK.png"));
	}

	// central menu, top row: tips on/off button, its state is shown by the tint
	id = palette.get_toggle_id(5);
	if (palette.object_id_is_valid(id)) {
		const std::string& path = resolve_button_icon("TIPS_BUTT.png");
		palette.set_object_button_image_file(id,
			cgv::utils::file::exists(path) ? path : resolve_button_icon("BLANK.png"));
	}

	palette.set_palette_changed();
}

void pointcloud_labeling_tool::flash_button_icon(int id)
{
	if (!palette.object_id_is_valid(id))
		return;
	// The instance counter and set point displays stay visually neutral.
	if (id == palette.get_shortcut_id(8))
		return;
	palette_icon_flash_until[id] = std::chrono::steady_clock::now() +
		std::chrono::duration_cast<std::chrono::steady_clock::duration>(
			std::chrono::duration<double>(palette_icon_flash_duration));
}

const std::string& pointcloud_labeling_tool::sound_alias(const std::string& file_name)
{
	auto it = sound_aliases.find(file_name);
	if (it != sound_aliases.end())
		return it->second;
	std::string alias;
#ifdef _WIN32
	std::string path = cgv::base::find_data_file("sound_effects/" + file_name, "MD", QUOTE_SYMBOL_VALUE(INPUT_DIR));
	if (path.empty())
		path = cgv::base::find_data_file("Immersive_labeling_pc/sound_effects/" + file_name, "MD", QUOTE_SYMBOL_VALUE(INPUT_DIR));
	if (!path.empty()) {
		std::replace(path.begin(), path.end(), '/', '\\');
		alias = "pclt_sound_" + std::to_string(sound_aliases.size());
		const std::string cmd = "open \"" + path + "\" type mpegvideo alias " + alias;
		if (mciSendStringA(cmd.c_str(), nullptr, 0, nullptr) != 0)
			alias.clear();
	}
#endif
	if (alias.empty())
		std::cerr << "[Sound] could not open sound_effects/" << file_name << "\n";
	return sound_aliases.emplace(file_name, alias).first->second;
}

void pointcloud_labeling_tool::play_sound(const std::string& file_name)
{
#ifdef _WIN32
	const std::string& alias = sound_alias(file_name);
	if (!alias.empty())
		mciSendStringA(("play " + alias + " from 0").c_str(), nullptr, 0, nullptr);
#endif
}

void pointcloud_labeling_tool::update_tablet_pointer()
{
	const vr::vr_kit_state* state = vr_view_ptr ? vr_view_ptr->get_current_vr_state() : nullptr;
	for (int hand = 0; hand < 2; ++hand) {
		// while captured the cursor stays where the trigger was pressed (in the palette frame)
		if (tablet_captured[hand])
			continue;
		const bool had_focus = tablet_focus[hand];
		tablet_focus[hand] = false;
		tablet_hover_object[hand] = -1;
		if (!state || !tablet_hand_allowed(hand) || state->controller[hand].status != vr::VRS_TRACKED || trigger_tool_active[hand])
			continue;
		const vec3 tip = cgv::math::pose_position(controller_poses[hand]) + hand_offset[hand];
		const vrui::palette::hover_result hover = palette.hover_test(tip, current_palette_pose(),
			had_focus ? tablet_hover_exit_distance : tablet_hover_distance,
			tablet_behind_distance, tablet_margin, tablet_button_tolerance);
		if (!hover.on_tablet)
			continue;
		tablet_focus[hand] = true;
		tablet_hover_object[hand] = hover.object;
		tablet_cursor_local[hand] = hover.cursor;
		tablet_normal_local[hand] = hover.normal;
	}
}

void pointcloud_labeling_tool::tablet_press(int hand)
{
	tablet_captured[hand] = true;
	tablet_pressed_object[hand] = tablet_hover_object[hand];
	if (!palette.object_id_is_valid(tablet_pressed_object[hand])) {
		tablet_pressed_object[hand] = -1;
		play_sound("BUTT_ERROR.mp3");
		return;
	}
	tablet_press_time[hand] = tablet_last_repeat_time[hand] = std::chrono::steady_clock::now();
	palette_click_rejected = false;
	palette.trigger_function(tablet_pressed_object[hand]);
	play_sound(palette_click_rejected ? "BUTT_ERROR.mp3" : "BUTT_CLICK.mp3");
}

void pointcloud_labeling_tool::tablet_release(int hand)
{
	tablet_captured[hand] = false;
	tablet_pressed_object[hand] = -1;
}

int pointcloud_labeling_tool::tablet_repeat_mode(int id)
{
	if (is_labeling_mode(interaction_mode)) {
		// +SZ/-SZ (painter, sculpt) and +VAL/-VAL (control points)
		if (id == palette.get_shortcut_id(0) || id == palette.get_shortcut_id(1))
			return 2;
		// +CNT/-CNT
		if (id == palette.get_shortcut_id(7) || id == palette.get_shortcut_id(9))
			return 1;
	}
	using lp = vrui::label_palette;
	switch (palette.mode_button_of(id)) {
	case lp::MB_CFG_SIZE_UP:
	case lp::MB_CFG_SIZE_DOWN:
	case lp::MB_CFG_VALUE_UP:
	case lp::MB_CFG_VALUE_DOWN:
		return 2;
	case lp::MB_TP_BG_UP:
	case lp::MB_TP_BG_DOWN:
	case lp::MB_TP_NEXT_SP:
	case lp::MB_TP_PREV_SP:
		return 1;
	default:
		return 0;
	}
}

void pointcloud_labeling_tool::update_tablet_hold_repeat()
{
	for (int hand = 0; hand < 2; ++hand) {
		if (!tablet_captured[hand] || !palette.object_id_is_valid(tablet_pressed_object[hand]) ||
			!palette.object_is_visible(tablet_pressed_object[hand]))
			continue;
		const int mode = tablet_repeat_mode(tablet_pressed_object[hand]);
		if (mode == 0)
			continue;
		const auto now = std::chrono::steady_clock::now();
		const double held = std::chrono::duration<double>(now - tablet_press_time[hand]).count();
		if (held < tablet_repeat_delay ||
			std::chrono::duration<double>(now - tablet_last_repeat_time[hand]).count() < tablet_repeat_interval)
			continue;
		int steps = 1;
		if (mode == 2) {
			// same curve as the CP stick: grows logarithmically and saturates at 10 steps after ~6 s
			const double t = held - tablet_repeat_delay;
			steps = (int)std::ceil(std::min(10.0, 1.0 + 9.0 * std::log1p(t) / std::log1p(6.0)));
		}
		for (int s = 0; s < steps; ++s)
			palette.trigger_function(tablet_pressed_object[hand]);
		tablet_last_repeat_time[hand] = now;
	}
}

void pointcloud_labeling_tool::refresh_button_icon_tints()
{
	const rgba normal_tint(1.0f, 1.0f, 1.0f, 1.0f);
	const rgba dark_tint(0.5f, 0.5f, 0.5f, 1.0f);

	const auto now = std::chrono::steady_clock::now();
	for (auto it = palette_icon_flash_until.begin(); it != palette_icon_flash_until.end(); ) {
		if (it->second <= now)
			it = palette_icon_flash_until.erase(it);
		else
			++it;
	}

	for (int id = 0; palette.object_id_is_valid(id); ++id)
		palette.set_object_icon_tint(id, normal_tint);

	// Persistent selection state: shown panel buttons are dark, hidden panel buttons are bright.
	int id_left = palette.get_toggle_id(0);
	if (palette.object_id_is_valid(id_left) && palette_show_colour_panel)
		palette.set_object_icon_tint(id_left, dark_tint);

	int id_right = palette.get_toggle_id(2);
	if (palette.object_id_is_valid(id_right) && palette_show_function_panel)
		palette.set_object_icon_tint(id_right, dark_tint);

	int id_tips = palette.get_toggle_id(5);
	if (palette.object_id_is_valid(id_tips) && show_tips)
		palette.set_object_icon_tint(id_tips, dark_tint);

	// a button held with the trigger stays pressed down
	for (int hand = 0; hand < 2; ++hand)
		if (tablet_captured[hand] && palette.object_id_is_valid(tablet_pressed_object[hand]))
			palette.set_object_icon_tint(tablet_pressed_object[hand], dark_tint);

	// mode dropup: the active mode is dark
	if (mode_dropdown_open) {
		const int id_mode = palette.get_mode_option_id(interaction_mode);
		if (palette.object_id_is_valid(id_mode))
			palette.set_object_icon_tint(id_mode, dark_tint);
	}

	// Common state pair in labeling modes: semantic vs instance view.
	int id_sem = palette.get_shortcut_id(5);
	int id_inst = palette.get_shortcut_id(6);
	if (palette.object_id_is_valid(id_sem) && palette.object_id_is_valid(id_inst)) {
		if (show_instance_colors)
			palette.set_object_icon_tint(id_inst, dark_tint);
		else
			palette.set_object_icon_tint(id_sem, dark_tint);
	}

	// Mode-specific state pair: row-2 left/right buttons are mutually exclusive states.
	int id_left_state = palette.get_shortcut_id(2);
	int id_right_state = palette.get_shortcut_id(3);
	if (palette.object_id_is_valid(id_left_state) && palette.object_id_is_valid(id_right_state)) {
		switch ((InteractionMode)interaction_mode) {
		case InteractionMode::LABELING:
			// painter_outpaint_mode=false => IN selected; true => OUT selected
			palette.set_object_icon_tint(painter_outpaint_mode ? id_right_state : id_left_state, dark_tint);
			break;
		case InteractionMode::LABELING_2:
			// sculpt_incrop_mode=true => IN selected; false => OUT selected
			palette.set_object_icon_tint(sculpt_incrop_mode ? id_left_state : id_right_state, dark_tint);
			break;
		case InteractionMode::LABELING_3:
			// cp_subtractive_mode=false => ADD P selected; true => DEL P selected
			palette.set_object_icon_tint(cp_subtractive_mode ? id_right_state : id_left_state, dark_tint);
			break;
		default:
			break;
		}
	}

	// TELEPORT / CONFIG state pairs: INSTANT vs SET PT, CLOD vs PROBE tool
	{
		const int state_ids[2] = {
			palette.get_mode_button_id(teleport_sp_mode
				? vrui::label_palette::MB_TP_SET_POINT : vrui::label_palette::MB_TP_INSTANT),
			palette.get_mode_button_id(config_mode_tool == (int)ConfigModeTools::CMT_PointSpacingProbe
				? vrui::label_palette::MB_CFG_PROBE_TOOL : vrui::label_palette::MB_CFG_CLOD_TOOL)
		};
		for (int id : state_ids)
			if (palette.object_id_is_valid(id))
				palette.set_object_icon_tint(id, dark_tint);
	}

	// Short click/toggle feedback wins over persistent state.
	for (const auto& kv : palette_icon_flash_until) {
		if (palette.object_id_is_valid(kv.first))
			palette.set_object_icon_tint(kv.first, dark_tint);
	}
}

void pointcloud_labeling_tool::refresh_palette_panel_visibility()
{
	// The bottom toggle panel is the main menu: it always follows the user and is never hidden.
	// The left/right toggles and the wrist activation gate drive the side panels, which hold
	// colours and labeling functions in the labeling modes and the controller shortcut menus in
	// TELEPORT and CONFIG. set_panel_visible() ignores redundant calls, so this is cheap per frame.
	const bool gate_open = is_palette_activation_pose();
	const bool show_left = palette_show_colour_panel && gate_open;
	const bool show_right = palette_show_function_panel && gate_open;
	const bool labeling = is_labeling_mode(interaction_mode);
	const bool teleport = (interaction_mode == (int)InteractionMode::TELEPORT);
	const bool config = (interaction_mode == (int)InteractionMode::CONFIG);
	palette.set_panel_visible(0, labeling && show_left);
	palette.set_panel_visible(1, labeling && show_right);
	palette.set_panel_visible(2, true);
	palette.set_panel_visible(vrui::label_palette::panel_teleport_left, teleport && show_left);
	palette.set_panel_visible(vrui::label_palette::panel_teleport_right, teleport && show_right);
	palette.set_panel_visible(vrui::label_palette::panel_config_left, config && show_left);
	palette.set_panel_visible(vrui::label_palette::panel_config_right, config && show_right);
}

void pointcloud_labeling_tool::refresh_teleport_sp_label()
{
	const int n = (int)teleport_set_points.size();
	if (teleport_sp_label_id != (uint32_t)-1) {
		std::string sp_text = teleport_sp_mode ? "[SP] Mode: SET-POINT\n" : "[SP] Mode: INSTANT\n";
		if (n > 0)
			sp_text += "SP " + std::to_string(teleport_selected_sp + 1) + " / " + std::to_string(n);
		else
			sp_text += "No set points";
		text_labels.update_label_text(teleport_sp_label_id, sp_text);
		text_labels.place_label(teleport_sp_label_id,
			left_tool_label_offset, tool_label_ori, CS_LEFT_CONTROLLER, LA_RIGHT, tool_label_scale);
	}
	// the GO SP button of the TELEPORT left menu shows the selected set point
	const int id = palette.get_mode_button_id(vrui::label_palette::MB_TP_GOTO_SP);
	if (palette.object_id_is_valid(id))
		palette.set_label_text(id, std::to_string(n > 0 ? teleport_selected_sp + 1 : 0) + "/" + std::to_string(n));
}

void pointcloud_labeling_tool::teleport_to_selected_set_point()
{
	if (teleport_set_points.empty() || teleport_selected_sp < 0 || teleport_selected_sp >= (int)teleport_set_points.size()) {
		std::cout << "[SP] No set points available." << std::endl;
		return;
	}
	const SetPoint& sp = teleport_set_points[teleport_selected_sp];
	// Convert SP local-space to current world-space (follows cloud transforms)
	mat4 local_to_world = point_server_ptr->get_point_cloud_model_transform();
	vec4 wp4 = local_to_world * vec4(sp.local_position, 1.0f);
	vec3 world_sp = vec3(wp4.x(), wp4.y(), wp4.z());
	// Same formula as teleport_ray: shift tracking origin by (target - ray_origin)
	const vr::vr_kit_state* state_ptr = vr_view_ptr->get_current_vr_state();
	if (!state_ptr)
		return;
	vec3 ray_origin, ray_direction;
	state_ptr->controller[1].put_ray(&ray_origin(0), &ray_direction(0));
	overview_mode = false;
	vec3 new_origin = vr_view_ptr->get_tracking_origin() + (world_sp - ray_origin);
	vr_view_ptr->set_tracking_origin(new_origin);
	std::cout << "[SP] Teleporting to SP " << (teleport_selected_sp + 1) << std::endl;
}

void pointcloud_labeling_tool::reset_to_table_view()
{
	//stores the pointclouds transformation state, restores on teleport
	stored_state.first = point_server_ptr->get_transformation_state();
	stored_state.second = source_point_cloud.ref_render_style();
	overview_mode = true;
	on_point_cloud_fit_table();
	// Position in front of and slightly above the table
	vr_view_ptr->set_tracking_origin(vec3(0.f, 1.2f, 1.0f));
}

void pointcloud_labeling_tool::apply_measured_spacing()
{
	//set scale corrected root level point spacing
	if (last_measured_l0_spacing > 0.0 && last_measured_l0_spacing < std::numeric_limits<float>::infinity()) {
		source_point_cloud.ref_render_style().spacing = last_measured_l0_spacing / source_point_cloud.ref_render_style().scale;
		update_member(&source_point_cloud.ref_render_style().spacing);
	}
}

void pointcloud_labeling_tool::handle_mode_menu_button(int mb)
{
	using lp = vrui::label_palette;
	const bool teleport = (interaction_mode == (int)InteractionMode::TELEPORT);
	const bool config = (interaction_mode == (int)InteractionMode::CONFIG);
	// buttons of the other mode are hidden and cannot be picked, this is only a safety net
	if ((mb <= lp::MB_TP_TABLE && !teleport) || (mb >= lp::MB_CFG_SIZE_UP && !config))
		return;

	// Larger steps than one stick event, a button press is a single discrete step.
	static constexpr float point_size_step = 0.05f;
	static constexpr float clod_step = 0.05f;
	static constexpr float probe_radius_step = 0.005f;

	switch (mb) {
	// ---------------- TELEPORT, left controller ----------------
	case lp::MB_TP_INSTANT:
	case lp::MB_TP_SET_POINT:
		// state pair, mirrors the left trigger
		teleport_sp_mode = (mb == lp::MB_TP_SET_POINT);
		refresh_teleport_sp_label();
		update_controller_labels();
		break;
	case lp::MB_TP_NEXT_SP:
	case lp::MB_TP_PREV_SP:
		// mirrors left stick left/right
		if (teleport_set_points.empty()) {
			palette_click_rejected = true;
			break;
		}
		{
			const int n = (int)teleport_set_points.size();
			const int dir = (mb == lp::MB_TP_NEXT_SP) ? 1 : -1;
			teleport_selected_sp = (teleport_selected_sp + dir + n) % n;
			refresh_teleport_sp_label();
		}
		break;
	case lp::MB_TP_CLEAR_SP:
		// mirrors left stick click
		if (teleport_set_points.empty()) {
			palette_click_rejected = true;
			break;
		}
		teleport_set_points.clear();
		teleport_selected_sp = 0;
		std::cout << "[SP] All set points cleared." << std::endl;
		refresh_teleport_sp_label();
		break;
	// ---------------- TELEPORT, right controller ----------------
	case lp::MB_TP_BG_UP:
	case lp::MB_TP_BG_DOWN:
		// mirrors right stick left/right
		{
			const float bg_new = cgv::math::clamp(bg_brightness + (mb == lp::MB_TP_BG_UP ? 0.1f : -0.1f), 0.0f, 1.0f);
			if (bg_new == bg_brightness)
				palette_click_rejected = true;
			bg_brightness = bg_new;
		}
		get_context()->set_bg_color(bg_brightness, bg_brightness, bg_brightness, 1.0f);
		break;
	case lp::MB_TP_GOTO_SP:
		// mirrors B
		if (teleport_set_points.empty())
			palette_click_rejected = true;
		teleport_to_selected_set_point();
		break;
	case lp::MB_TP_TABLE:
		// mirrors A
		reset_to_table_view();
		break;
	// ---------------- CONFIG, left controller ----------------
	case lp::MB_CFG_SIZE_UP:
	case lp::MB_CFG_SIZE_DOWN:
		// mirrors left stick left/right
		if (source_point_cloud.get_nr_points() > 0) {
			auto& style = source_point_cloud.ref_render_style();
			const float size_new = std::max(0.01f, style.pointSize + (mb == lp::MB_CFG_SIZE_UP ? point_size_step : -point_size_step));
			if (size_new == style.pointSize)
				palette_click_rejected = true;
			style.pointSize = size_new;
			update_member(&style.pointSize);
			update_clod_parameters_label();
		}
		else {
			palette_click_rejected = true;
		}
		break;
	// ---------------- CONFIG, right controller ----------------
	case lp::MB_CFG_VALUE_UP:
	case lp::MB_CFG_VALUE_DOWN: {
		// mirrors right stick left/right: probe radius or CLOD factor, depending on the tool
		const float sign = (mb == lp::MB_CFG_VALUE_UP) ? 1.0f : -1.0f;
		if (config_mode_tool == (int)ConfigModeTools::CMT_PointSpacingProbe) {
			const float radius_new = std::max(0.005f, sphere_style_rhand.radius + sign * probe_radius_step);
			if (radius_new == sphere_style_rhand.radius)
				palette_click_rejected = true;
			sphere_style_rhand.radius = radius_new;
		}
		else if (source_point_cloud.get_nr_points() > 0) {
			auto& style = source_point_cloud.ref_render_style();
			const float clod_new = std::max(0.01f, style.CLOD + sign * clod_step);
			if (clod_new == style.CLOD)
				palette_click_rejected = true;
			style.CLOD = clod_new;
			update_member(&style.CLOD);
			update_clod_parameters_label();
		}
		else {
			palette_click_rejected = true;
		}
		break;
	}
	case lp::MB_CFG_CLOD_TOOL:
	case lp::MB_CFG_PROBE_TOOL:
		// state pair, mirrors the right grip
		config_mode_tool = (mb == lp::MB_CFG_PROBE_TOOL)
			? (int)ConfigModeTools::CMT_PointSpacingProbe
			: (int)ConfigModeTools::CMT_CLODParameters;
		update_interaction_mode(InteractionMode::CONFIG);
		break;
	case lp::MB_CFG_APPLY:
		// mirrors B / A
		apply_measured_spacing();
		break;
	default:
		break;
	}
}

bool pointcloud_labeling_tool::step_interaction_mode(int direction)
{
	const int n = (int)InteractionMode::NUM_OF_INTERACTIONS;
	return select_interaction_mode(((interaction_mode + direction) % n + n) % n);
}

void pointcloud_labeling_tool::set_mode_dropdown_open(bool open)
{
	mode_dropdown_open = open;
	for (int k = 0; k < vrui::label_palette::num_mode_options; ++k)
		palette.set_object_visibility(palette.get_mode_option_id(k), open);
}

bool pointcloud_labeling_tool::select_interaction_mode(int mode)
{
	if (mode < 0 || mode >= (int)InteractionMode::NUM_OF_INTERACTIONS)
		return false;
	if (mode == interaction_mode)
		return true;
	if (session_in_progress()) {
		std::cout << "Mode change blocked: confirm or cancel active session first." << std::endl;
		show_session_warning();
		return false;
	}
	interaction_mode = mode;
	std::cout << "changed to interaction mode " << interaction_mode << std::endl;
	update_interaction_mode((InteractionMode)interaction_mode);
	return true;
}

void pointcloud_labeling_tool::apply_palette_lock()
{
	if (palette_lock_side_panels) {
		// Freeze the frame the palette is drawn in. The side panels are already placed in it,
		// so they simply stop moving; only the bottom panel has to be corrected per frame.
		palette_locked_anchor = live_palette_anchor();
		std::cout << "[Palette] Side panels locked in place.\n";
	}
	else {
		std::cout << "[Palette] Side panels follow the view again.\n";
	}
	palette_last_follow_rel_valid = false;
	refresh_dynamic_button_icons();
}

void pointcloud_labeling_tool::set_palette_mode(int position)
{
	if (palette_position == position)
		return;
	palette_position = position;
	apply_palette_layout();
	// the frozen anchor was captured in the frame of the previous mode, so re-capture it in
	// the new one instead of leaving the palette somewhere behind
	if (palette_lock_side_panels)
		apply_palette_lock();
	refresh_dynamic_button_icons();
	update_member(&palette_position);
}

void pointcloud_labeling_tool::apply_palette_layout()
{	// capture the layout produced by build() once so repeated re-layouts stay idempotent
	if (palette_base_positions.empty()) {
		for (int id = 0; palette.object_id_is_valid(id); ++id)
			palette_base_positions.push_back(palette.object_position(id));
	}
	if (palette_base_positions.empty())
		return;

	const size_t count = palette_base_positions.size();
	const bool head_anchored = (palette_position == (int)PalettePosition::HEAD_SIDES);

	// Panel 0: colour grid, brush shapes and clipboard. Panel 1: the function buttons.
	// Panel 2: the bottom main menu. Panels 3-6: left/right menus of TELEPORT and CONFIG.
	static constexpr int num_layout_panels = 7;
	std::vector<int> panel_of(count, 0);
	for (int pos = 0; pos < 13; ++pos) {
		const int id = palette.get_shortcut_id(pos);
		if (id >= 0 && (size_t)id < count)
			panel_of[id] = 1;
	}
	const int cp_equation = palette.get_cp_equation_id();
	for (int i = 0; i < vrui::label_palette::num_toggles; ++i) {
		const int id = palette.get_toggle_id(i);
		if (id >= 0 && (size_t)id < count)
			panel_of[id] = 2;
	}
	for (int b = 0; b < vrui::label_palette::MB_NUM; ++b) {
		const int id = palette.get_mode_button_id(b);
		if (id >= 0 && (size_t)id < count)
			panel_of[id] = vrui::label_palette::mode_button_panel(b);
	}
	const int mode_indicator = palette.get_mode_indicator_id();
	if (mode_indicator >= 0 && (size_t)mode_indicator < count)
		panel_of[mode_indicator] = 2;
	std::vector<char> is_mode_option(count, 0);
	for (int k = 0; k < vrui::label_palette::num_mode_options; ++k) {
		const int id = palette.get_mode_option_id(k);
		if (id >= 0 && (size_t)id < count) {
			panel_of[id] = 2;
			is_mode_option[id] = 1;
		}
	}
	for (size_t id = 0; id < count; ++id)
		palette.set_object_panel((int)id, panel_of[id]);

	palette_follow_object_ids.clear();
	palette_follow_object_pos.clear();
	palette_follow_object_rot.clear();
	palette_last_follow_rel_valid = false;

	// Centre each panel on its own content so every panel ends up centred on its direction.
	vec3 centre[num_layout_panels];
	int members[num_layout_panels];
	for (int panel = 0; panel < num_layout_panels; ++panel) {
		centre[panel] = vec3(0.f);
		members[panel] = 0;
	}
	for (size_t id = 0; id < count; ++id) {
		// the mode indicator and the protection toggle (top row) must not shift the central menu buttons
		if ((int)id == mode_indicator || (int)id == palette.get_toggle_id(4) || (int)id == palette.get_toggle_id(5) || (int)id == cp_equation || is_mode_option[id])
			continue;
		centre[panel_of[id]] += palette_base_positions[id];
		++members[panel_of[id]];
	}
	for (int panel = 0; panel < num_layout_panels; ++panel)
		if (members[panel] > 0)
			centre[panel] /= (float)members[panel];
	// Colours, function buttons and the mode menus form one block that keeps the arrangement of the
	// hand palette, so they share a single frame and their rows line up with each other.
	{
		const int side_members = members[0] + members[1];
		vec3 side_centre(0.f);
		if (side_members > 0)
			side_centre = (centre[0] * (float)members[0] + centre[1] * (float)members[1]) / (float)side_members;
		centre[0] = centre[1] = side_centre;
		centre[vrui::label_palette::panel_teleport_left] = centre[vrui::label_palette::panel_config_left] = side_centre;
		centre[vrui::label_palette::panel_teleport_right] = centre[vrui::label_palette::panel_config_right] = side_centre;
	}

	const mat3 upright = palette_upright_rotation();
	const float angle = cgv::math::deg2rad(palette_panel_angle_deg);

	// lowest row of the bottom menu; compressing the rows keeps it fixed
	float bottom_menu_y = std::numeric_limits<float>::max();
	for (size_t id = 0; id < count; ++id)
		if (panel_of[id] == 2 && !is_mode_option[id])
			bottom_menu_y = std::min(bottom_menu_y, (upright * (palette_base_positions[id] - centre[2])).y());

	for (size_t id = 0; id < count; ++id) {
		const int panel = panel_of[id];

		// In the hand mounted mode only the bottom toggle panel stays floating in front of the
		// user; the colour grid and the function buttons go back onto the flat controller tray.
		if (!head_anchored && panel != 2) {
			palette.set_object_placement((int)id, palette_base_positions[id], quat(1.f, 0.f, 0.f, 0.f));
			continue;
		}

		// the side block swings to +angle (left), the bottom menu stays dead ahead
		const float panel_yaw = (palette_split_panels && panel != 2) ? angle : 0.f;
		const mat3 yaw = palette_yaw_rotation(panel_yaw);

		// object offset inside its upright panel, then push the panel out along its own forward
		const vec3 in_panel_raw = upright * (palette_base_positions[id] - centre[panel]);
		vec3 in_panel = in_panel_raw;
		if (panel == 2) {
			in_panel.y() = bottom_menu_y + (in_panel_raw.y() - bottom_menu_y) * palette_toggle_row_scale;
			in_panel.x() = in_panel_raw.x() * palette_toggle_col_scale;
		}
		const float height = palette_head_height + ((panel == 2) ? palette_toggle_drop : 0.f);
		const float distance = palette_head_distance - ((panel == 2) ? palette_toggle_pull : 0.f);
		const vec3 panel_centre(0.f, height, -std::max(distance, 0.05f));
		const vec3 in_anchor = in_panel + panel_centre;

		// Static vertical tilt: a button above eye level tips down, one below tips up, so every
		// button faces the headset centre. This is what makes the low bottom panel readable and
		// it applies to every row of every panel. Only the orientation changes, the buttons stay
		// on their flat panel.
		const float depth = std::max(-in_anchor.z(), 0.05f);
		const float pitch = palette_button_tilt * std::atan2(in_anchor.y(), depth);

		const vec3 position = yaw * in_anchor;

		// the panel faces back at the user: its +z (which upright maps the tray normal to)
		// points from the panel towards the anchor
		const quat rotation = quat(mat3(yaw * palette_pitch_rotation(pitch) * upright));
		palette.set_object_placement((int)id, position, rotation);

		// remember the head anchor frame placement of the bottom panel; it always follows the
		// user, so update_panel_followers() re-expresses it in whatever frame is rendered
		if (panel == 2) {
			palette_follow_object_ids.push_back((int)id);
			palette_follow_object_pos.push_back(position);
			palette_follow_object_rot.push_back(rotation);
		}
	}

	palette.set_label_coordinate_system(CS_CUSTOM);
	refresh_palette_panel_visibility();
	palette.set_palette_changed();
}
///
bool pointcloud_labeling_tool::handle(cgv::gui::event & e)
{
	//auto start_t = std::chrono::steady_clock::now();
	if ((e.get_flags() & cgv::gui::EF_VR) == 0)
		return false;
	
	auto& chunked_points = point_server_ptr->ref_chunks();

	switch (e.get_kind()) {
		case cgv::gui::EID_POSE:
		{
			cgv::gui::vr_pose_event& vrpe = static_cast<cgv::gui::vr_pose_event&>(e);
			// check for controller pose events
			int ci = vrpe.get_trackable_index();

			if (ci == -1) {
				hmd_last_pos = vrpe.get_last_position();
				hmd_pos = vrpe.get_position();
				hmd_last_ori = vrpe.get_last_orientation();
				hmd_ori = vrpe.get_orientation();
				hmd_ori3 = vrpe.get_orientation();
				hmd_pose34 = vrpe.get_pose_matrix();
				mat3 rot_palette;
				vec3 trans_palette = vec3(0.0, 0.0, 0.20);
				rot_palette.identity();
				rot_palette.set_col(0, vec3(1, 0, 0));
				rot_palette.set_col(1, vec3(0, 1, 0));
				rot_palette.set_col(2, vec3(0, 0, 1));
				hmd_trans_palette = cgv::math::pose_construct(rot_palette, cgv::math::pose_position(hmd_pose34) + trans_palette);
				//hmd_trans_palette.col(4) = hmd_trans_palette.col(4) + trans_palette;
				if (tra_hmd && vrpe.get_last_position()) {
					tra_las_points.push_back(hmd_last_pos);
					trajectory_points.push_back(hmd_pos);
					tra_las_ori.push_back(hmd_last_ori);
					trajectory_orientation.push_back(hmd_ori);
					post_redraw();
				}
			}

			// process pose events of the first two controllers
			if (ci < 0 || ci >= 2) {
				return true;
			}
			// store pose for later use
			controller_poses[ci] = vrpe.get_pose_matrix();
			if (ci != -1) {
				pos = vrpe.get_position();
				ori = vrpe.get_orientation();
			}

			// update the pointer offset of the hand
			{
				vec3 off = initial_offset_rhand;
				vrpe.get_quaternion().rotate(off);
				hand_offset[ci] = off;
			}
			// pick a mode
			if (is_selecting_mode)
			{
				vec3 picking_position_lhand = cgv::math::pose_position(controller_poses[mode_selection_hand]);
				float dist;
				//int nearest_mode_idx = mode_options.trigger_mode(picking_position_lhand, dist);
			}

			// both grips: scale by the change of the hand distance, pivoting on the midpoint
			if (grab_held[0] && grab_held[1]) {
				const vec3 p0 = cgv::math::pose_position(controller_poses[0]);
				const vec3 p1 = cgv::math::pose_position(controller_poses[1]);
				const float hand_distance = (p1 - p0).length();
				if (two_hand_scaling_valid && two_hand_last_distance > 1e-3f && hand_distance > 1e-3f) {
					const float new_scale = point_server_ptr->ref_point_cloud_scale() * (hand_distance / two_hand_last_distance);
					mat4 model_transform = cgv::math::translate4(point_server_ptr->ref_point_cloud_position())
						* cgv::math::rotate4<float>(point_server_ptr->ref_point_cloud_rotation())
						* cgv::math::scale4(point_server_ptr->ref_point_cloud_scale(), point_server_ptr->ref_point_cloud_scale(), point_server_ptr->ref_point_cloud_scale());

					rescale_point_cloud(new_scale);

					mat4 new_model_transform = cgv::math::translate4(point_server_ptr->ref_point_cloud_position())
						* cgv::math::rotate4<float>(point_server_ptr->ref_point_cloud_rotation())
						* cgv::math::scale4(point_server_ptr->ref_point_cloud_scale(), point_server_ptr->ref_point_cloud_scale(), point_server_ptr->ref_point_cloud_scale());

					// the cloud grows and shrinks around its own centre, not around the hands
					vec4 center_in_model_cs = cloud_center_model.lift();
					vec4 center = model_transform * center_in_model_cs;
					vec4 new_center = new_model_transform * center_in_model_cs;
					point_server_ptr->ref_point_cloud_position() += (vec3)(center - new_center);
					if (last_measured_l0_spacing > 0.0 && last_measured_l0_spacing < std::numeric_limits<float>::infinity()) {
						source_point_cloud.ref_render_style().scale = new_scale;
						update_member(&source_point_cloud.ref_render_style().scale);
					}
				}
				two_hand_last_distance = hand_distance;
				two_hand_scaling_valid = true;
			}
			else
				two_hand_scaling_valid = false;

			// a single grip grabs the cloud with that hand
			const int grab_hand = (grab_held[0] && grab_held[1]) ? -1 : (grab_held[1] ? 1 : (grab_held[0] ? 0 : -1));
			if (grab_hand != grab_filter_hand) {
				grab_filter_valid = false;
				grab_filter_hand = grab_hand;
			}
			if (grab_hand >= 0 && ci == grab_hand) {
				// follow a low-pass filtered hand so tremor does not jitter the cloud (and the clod reduction)
				const auto now = std::chrono::steady_clock::now();
				if (!grab_filter_valid) {
					grab_filtered_pose = controller_poses[grab_hand];
					grab_filter_time = now;
					grab_filter_valid = true;
				}
				const mat34 last_pose = grab_filtered_pose;
				const float dt = std::chrono::duration<float>(now - grab_filter_time).count();
				grab_filter_time = now;
				grab_filtered_pose = blend_poses(grab_filtered_pose, controller_poses[grab_hand],
					smoothing_alpha(std::min(dt, 0.25f), grab_smoothing_time));
				const mat34& grab_pose = grab_filtered_pose;

				vec3 movement = grab_pose.col(3) - last_pose.col(3);
				//calculate rotation delta
				quat to = quat(mat3(3, 3, grab_pose.begin()));
				quat from = quat(mat3(3, 3, last_pose.begin()));
				quat delta_rotation = to * from.conj(); //delta_rotation = to*inv(from), conjugate of rotation quaternion == inverse of rotation quaternion
				// move pointcloud from RGBD_INPUT tool
				{ // move source_pc
					mat4 concat_mat = point_server_ptr->get_point_cloud_model_transform();

					mat4 linear_transform = cgv::math::translate4(grab_pose.col(3) + movement) * delta_rotation.get_homogeneous_matrix() * cgv::math::translate4(-grab_pose.col(3)) * concat_mat;

					mat3 rotation;
					for (int j = 0; j < 3; ++j) {
						for (int i = 0; i < 3; ++i) {
							rotation(i, j) = linear_transform(i, j);
						}
						rotation(j, j) /= point_server_ptr->ref_point_cloud_scale();
					}
					quat q_rotation = quat(rotation);
					vec4 point_cloud_translation = linear_transform.col(3);
					point_server_ptr->ref_point_cloud_rotation() = cgv::math::rad2deg(to_euler_angels(q_rotation));
					point_server_ptr->ref_point_cloud_position() = vec3(point_cloud_translation.x(), point_cloud_translation.y(), point_cloud_translation.z());
					if (box_shaped_selection.phase() == box_selection_phase::FIRST_POINT_CONFIRMED || box_shaped_selection.phase() == box_selection_phase::SECOND_POINT_CONFIRMED) {
						//std::cout << "ori:" << box_shaped_selection.orientation() << std::endl;

						//compute the matrix between point cloud and box
						box_shaped_selection.point(0) = vec3(point_cloud_translation.x(), point_cloud_translation.y(), point_cloud_translation.z()) + box_shaped_selection.point(0);
						box_shaped_selection.point(1) = vec3(point_cloud_translation.x(), point_cloud_translation.y(), point_cloud_translation.z()) + box_shaped_selection.point(1);
						box_shaped_selection.orientation() = q_rotation * box_shaped_selection.orientation();
						//box_shaped_selection.translation() = vec3(point_cloud_translation.x(), point_cloud_translation.y(), point_cloud_translation.z()) + box_shaped_selection.translation();
						box_shaped_selection.update_selection();
					}
				}
			}

			// palette buttons are no longer touched by passing through them, see update_tablet_pointer()
			// the tool members (offset, shape poses) describe the hand of this event while it is handled
			const bool tool_hand_event = hand_carries_tool(ci);
			set_tool_hand(tool_hand_event ? ci : 1);
			if (is_labeling_mode(interaction_mode) && tool_hand_event)
			{
				vec3 picking_position_rhand = cgv::math::pose_position(controller_poses[point_selection_hand]) + curr_offset_rhand;

				// continue based labeling tool mode
				if (point_editing_tool == pallete_tool::PT_SELECTION) {
					if (box_shaped_selection.phase() == box_selection_phase::FIRST_POINT_CONFIRMED && ci == box_owner_hand) {
						// the other hand gives the box its orientation
						box_shaped_selection.orientation() = quat(mat3(3, 3, vr_view_ptr->get_current_vr_state()->controller[1 - ci].pose));
					}
					//check if controller is near enough to a corner node
					if (box_shaped_selection.phase() == box_selection_phase::SECOND_POINT_CONFIRMED) {
						int touched_corner = -1;
						auto& corners = box_shaped_selection.get_corners();
						for (int i = 0; i < corners.size(); ++i) {
							const vec3& corner = corners[i];
							float current_dist = (corner - picking_position_rhand).length();
							if (current_dist < box_shaped_selection.corner_node_radius()) {
								touched_corner = i;
								break;
							}
						}
						if (touched_corner >= 0) {
							selection_touched_corner = touched_corner;
							selection_touched_hand = ci;
						}
						else if (selection_touched_hand == ci || selection_touched_hand < 0) {
							selection_touched_corner = -1;
							selection_touched_hand = -1;
						}
					}
				}

			}

			/// repeating actions while the trigger is held
			auto& state = vrpe.get_state();
			if (tool_hand_event) {
				if ((state.controller[ci].axes[2] > 0.25 && !tablet_blocks_tool(ci)) || (ci == 1 && start_l)) {
					// label points if trigger is pressed
					if ((InteractionMode)interaction_mode == InteractionMode::LABELING_2) {
						// --- SCULPT MODE: hide points with brush ---
						if (point_editing_tool == pallete_tool::PT_BRUSH) {
							cgv::render::context& ctx = *get_context();
							point_server_ptr->ref_interaction_settings() = point_cloud_interaction_settings;
							// Disable history for ALL sculpt operations
							point_server_ptr->ref_interaction_settings().enable_history = false;

							// Apply marker bit to all visible points (once per sculpt session)
							if (!sculpt_marker_applied) {
								sculpt_marker_applied = true;
								GLint marker = make_label(0, (uint32_t)SCULPT_MARKER_BIT);
								point_server_ptr->label_all_points(marker, (GLint)point_label_group::VISIBLE, 0, point_label_operation::OR);
							}

							if (!sculpt_incrop_mode) {
								// OUTCROP: remove VISIBLE bit from points INSIDE brush (continuous)
								GLint hide_label = ~make_label(0, point_label_group::VISIBLE);
								GLint affect_mask = (GLint)point_label_group::VISIBLE;
								GLint exclude_mask = 0;

								switch (point_selection_shape) {
								case SS_SPHERE:
									point_server_ptr->label_points_in_sphere(hide_label, affect_mask, exclude_mask, cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(sphere_style_rhand.radius), sphere_style_rhand.radius, point_label_operation::AND);
									break;
								case SS_CUBOID:
									point_server_ptr->label_points_in_box(hide_label, affect_mask, exclude_mask, cube_rhand, cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(cube_rhand.get_extent().z()*0.5f), cube_orientation_rhand, point_label_operation::AND);
									break;
								case SS_CONE:
									point_server_ptr->label_points_in_cone(hide_label, affect_mask, exclude_mask, cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(0.0f), cone_height, cone_orientation_rhand, point_label_operation::AND);
									break;
								case SS_CYLINDER:
									point_server_ptr->label_points_in_cylinder(hide_label, affect_mask, exclude_mask, cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(cylinder_radius), cylinder_radius, cylinder_height, cylinder_orientation_rhand, point_label_operation::AND);
									break;
								case SS_PLANE:
									point_server_ptr->label_points_by_clipping(hide_label, affect_mask, exclude_mask, cgv::math::pose_position(controller_poses[point_selection_hand]) + curr_offset_rhand, cgv::math::pose_orientation(controller_poses[point_selection_hand]), plane_invert_selection, point_label_operation::AND);
									break;
								}
							}
							else if (!sculpt_incrop_triggered[ci]) {
								// INCROP: edge-triggered — hide visible points OUTSIDE brush only
								sculpt_incrop_triggered[ci] = true;
								GLint mark_label = make_label(0, (uint32_t)point_label_group::SELECTED_BIT);
								GLint hide_label = ~make_label(0, point_label_group::VISIBLE);
								GLint unmark_label = ~make_label(0, (uint32_t)point_label_group::SELECTED_BIT);

								// Pass 1: Mark visible points INSIDE brush with SELECTED_BIT (protect them)
								switch (point_selection_shape) {
								case SS_SPHERE:
									point_server_ptr->label_points_in_sphere(mark_label, (GLint)point_label_group::VISIBLE, 0, cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(sphere_style_rhand.radius), sphere_style_rhand.radius, point_label_operation::OR);
									break;
								case SS_CUBOID:
									point_server_ptr->label_points_in_box(mark_label, (GLint)point_label_group::VISIBLE, 0, cube_rhand, cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(cube_rhand.get_extent().z()*0.5f), cube_orientation_rhand, point_label_operation::OR);
									break;
								case SS_CONE:
									point_server_ptr->label_points_in_cone(mark_label, (GLint)point_label_group::VISIBLE, 0, cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(0.0f), cone_height, cone_orientation_rhand, point_label_operation::OR);
									break;
								case SS_CYLINDER:
									point_server_ptr->label_points_in_cylinder(mark_label, (GLint)point_label_group::VISIBLE, 0, cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(cylinder_radius), cylinder_radius, cylinder_height, cylinder_orientation_rhand, point_label_operation::OR);
									break;
								case SS_PLANE:
									point_server_ptr->label_points_by_clipping(mark_label, (GLint)point_label_group::VISIBLE, 0, cgv::math::pose_position(controller_poses[point_selection_hand]) + curr_offset_rhand, cgv::math::pose_orientation(controller_poses[point_selection_hand]), plane_invert_selection, point_label_operation::OR);
									break;
								}

								// Pass 2: Hide all VISIBLE points that DON'T have SELECTED_BIT (exclude marked ones)
								point_server_ptr->label_all_points(hide_label, (GLint)point_label_group::VISIBLE, (GLint)point_label_group::SELECTED_BIT, point_label_operation::AND);

								// Pass 3: Remove SELECTED_BIT from all points (cleanup temp marker)
								point_server_ptr->label_all_points(unmark_label, (GLint)point_label_group::GROUP_MASK, 0, point_label_operation::AND);
							}
						}
					}
					else if ((InteractionMode)interaction_mode == InteractionMode::LABELING) {
						if (point_editing_tool == pallete_tool::PT_BRUSH && !check_instance_constraint()) {
							if (instance_warning_label_id != (uint32_t)-1) {
								text_labels.show_label(instance_warning_label_id);
								instance_warning_hide_time = std::chrono::steady_clock::now() + std::chrono::seconds(3);
							}
						}
						else if (point_editing_tool == pallete_tool::PT_BRUSH && check_instance_constraint()) {
							if (!painter_session_active) {
								painter_session_active = true;
								painter_session_instance_map = instance_to_semantic;
							}
							// Register instance->semantic mapping if instance > 0 and semantic > 0
							if (instance_counter > 0 && picked_semantic_id > 0)
								instance_to_semantic[instance_counter] = picked_semantic_id;

							cgv::render::context& ctx = *get_context();

							std::chrono::steady_clock::time_point start_labeling, stop_labeling;
							start_labeling = std::chrono::steady_clock::now();

							point_server_ptr->ref_interaction_settings() = point_cloud_interaction_settings;

							if (!painter_outpaint_mode) {
								// INPAINT: label points INSIDE brush (normal behavior)
								switch (point_selection_shape) {
								case SS_SPHERE:
									point_server_ptr->label_points_in_sphere(picked_label, point_selection_group_mask, point_selection_exclude_group_mask, cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(sphere_style_rhand.radius), sphere_style_rhand.radius, picked_label_operation);
									break;
								case SS_PLANE:
									point_server_ptr->label_points_by_clipping(picked_label, point_selection_group_mask, point_selection_exclude_group_mask,
										cgv::math::pose_position(controller_poses[point_selection_hand]) + curr_offset_rhand,
										cgv::math::pose_orientation(controller_poses[point_selection_hand]), plane_invert_selection, picked_label_operation);
									break;
								case SS_CUBOID:
									point_server_ptr->label_points_in_box(picked_label, point_selection_group_mask, point_selection_exclude_group_mask,
										cube_rhand, cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(cube_rhand.get_extent().z()*0.5f), cube_orientation_rhand, picked_label_operation);
									break;
								case SS_CONE:
									point_server_ptr->label_points_in_cone(picked_label, point_selection_group_mask, point_selection_exclude_group_mask,
										cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(0.0f), cone_height, cone_orientation_rhand, picked_label_operation);
									break;
								case SS_CYLINDER:
									point_server_ptr->label_points_in_cylinder(picked_label, point_selection_group_mask, point_selection_exclude_group_mask,
										cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(cylinder_radius), cylinder_radius, cylinder_height, cylinder_orientation_rhand, picked_label_operation);
									break;
								case SS_ALL:
								{
									//disable rollback for this operation
									bool history_flag = point_cloud_interaction_settings.enable_history;
									point_cloud_interaction_settings.enable_history = false;
									point_server_ptr->label_all_points(picked_label, point_selection_group_mask, point_selection_exclude_group_mask, picked_label_operation);
									point_cloud_interaction_settings.enable_history = history_flag;
									break;
								}
								}
							}
							else if (!painter_outpaint_triggered[ci]) {
								// OUTPAINT: edge-triggered — label all points OUTSIDE brush
								painter_outpaint_triggered[ci] = true;
								GLint mark_label = make_label(0, (uint32_t)point_label_group::SELECTED_BIT);
								GLint unmark_label = ~make_label(0, (uint32_t)point_label_group::SELECTED_BIT);

								// Disable history for temp marker passes (only Pass 2 should be undoable)
								bool history_flag = point_cloud_interaction_settings.enable_history;
								point_server_ptr->ref_interaction_settings().enable_history = false;

								// Pass 1: Mark points INSIDE brush with SELECTED_BIT (protect them from labeling)
								switch (point_selection_shape) {
								case SS_SPHERE:
									point_server_ptr->label_points_in_sphere(mark_label, point_selection_group_mask, point_selection_exclude_group_mask, cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(sphere_style_rhand.radius), sphere_style_rhand.radius, point_label_operation::OR);
									break;
								case SS_PLANE:
									point_server_ptr->label_points_by_clipping(mark_label, point_selection_group_mask, point_selection_exclude_group_mask,
										cgv::math::pose_position(controller_poses[point_selection_hand]) + curr_offset_rhand,
										cgv::math::pose_orientation(controller_poses[point_selection_hand]), plane_invert_selection, point_label_operation::OR);
									break;
								case SS_CUBOID:
									point_server_ptr->label_points_in_box(mark_label, point_selection_group_mask, point_selection_exclude_group_mask,
										cube_rhand, cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(cube_rhand.get_extent().z()*0.5f), cube_orientation_rhand, point_label_operation::OR);
									break;
								case SS_CONE:
									point_server_ptr->label_points_in_cone(mark_label, point_selection_group_mask, point_selection_exclude_group_mask,
										cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(0.0f), cone_height, cone_orientation_rhand, point_label_operation::OR);
									break;
								case SS_CYLINDER:
									point_server_ptr->label_points_in_cylinder(mark_label, point_selection_group_mask, point_selection_exclude_group_mask,
										cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(cylinder_radius), cylinder_radius, cylinder_height, cylinder_orientation_rhand, point_label_operation::OR);
									break;
								case SS_ALL:
									// outpaint with SS_ALL makes no sense (nothing is inside → everything outside)
									point_server_ptr->ref_interaction_settings().enable_history = history_flag;
									point_server_ptr->label_all_points(picked_label, point_selection_group_mask, point_selection_exclude_group_mask, picked_label_operation);
									break;
								}

								if (point_selection_shape != SS_ALL) {
									// Pass 2: Label all points that DON'T have SELECTED_BIT (i.e. outside the brush)
									// Re-enable history so this is the only undoable operation
									point_server_ptr->ref_interaction_settings().enable_history = history_flag;
									point_server_ptr->label_all_points(picked_label, point_selection_group_mask,
										point_selection_exclude_group_mask | (GLint)point_label_group::SELECTED_BIT, picked_label_operation);

									// Pass 3: Clear SELECTED_BIT from all points (cleanup temp marker)
									// Disable history again — this is just cleanup, not undoable
									point_server_ptr->ref_interaction_settings().enable_history = false;
									point_server_ptr->label_all_points(unmark_label, (GLint)point_label_group::GROUP_MASK, 0, point_label_operation::AND);
								}

								// Restore history setting
								point_server_ptr->ref_interaction_settings().enable_history = history_flag;
							}

							stop_labeling = std::chrono::steady_clock::now();
							diff_label_cpu = stop_labeling - start_labeling;
							if (enable_performance_stats) {
								labeling_time_cpu.update(diff_label_cpu.count());
								last_labeling_time_cpu = labeling_time_cpu.last() * 1e3;
								avg_labeling_time_cpu = labeling_time_cpu.average<double>() * 1e3;
								update_views(&avg_labeling_time_cpu);
								update_views(&last_labeling_time_cpu);
								if (labeling_cpu_watch_file_ptr && log_labeling_cpu_time) {
									*labeling_cpu_watch_file_ptr << diff_label_cpu.count() * 1e3 << "\n";
								}
							}
						}
						else if (point_editing_tool == pallete_tool::PT_SELECTION) {
							//if (box_shaped_selection.phase() == box_selection_phase::NO_POINT_CONFIRMED) {
								//first point is set in on_throttle_threshold method
							//}
							if (box_shaped_selection.phase() == box_selection_phase::FIRST_POINT_CONFIRMED) {
								//set second point as long trigger is held (only by the hand that set the first point)
								if (ci == box_owner_hand) {
									box_shaped_selection.point(1) = cgv::math::pose_position(controller_poses[ci]) + shape_offset(0.f);
									//box_shaped_selection.orientation() = vrpe.get_quaternion();
									box_shaped_selection.update_selection();
								}
							}
							else if (box_shaped_selection.phase() == box_selection_phase::SECOND_POINT_CONFIRMED) {
								if (selection_touched_corner >= 0 && selection_touched_hand == ci) {
									//change selection box if touched at corner
									vec3 picking_position = cgv::math::pose_position(controller_poses[point_selection_hand]) + curr_offset_rhand;
									box_shaped_selection.set_corner(selection_touched_corner, picking_position);
									if (box_shaped_selection_is_constraint)
										point_server_ptr->set_constraint_box((GLint)point_label_group::PROTECTED_BIT, box_shaped_selection.box(), box_shaped_selection.translation(), box_shaped_selection.orientation(), true);
								}
							}
						}
					}
					else if ((InteractionMode)interaction_mode == InteractionMode::TELEPORT) {
						static constexpr int cid = 1;
						//draw teleport destination
						draw_teleport_destination = point_server_ptr->raycast_points(-controller_poses[cid].col(2), controller_poses[cid].col(3), teleport_ray_radius, teleport_destination_t, teleport_destination_point);
					}
					else if ((InteractionMode)interaction_mode == InteractionMode::LABELING_3 && cp_ray_active[ci]) {
						const int cid = ci;
						// only the ray and hit marker are shown while held; the label spread is computed on release
						cp_hit_valid[ci] = point_server_ptr->raycast_points(-controller_poses[cid].col(2), controller_poses[cid].col(3), teleport_ray_radius, cp_hit_t[ci], cp_hit_point[ci]);
					}
					else if ((InteractionMode)interaction_mode == InteractionMode::CONFIG) 
					{
						if (config_mode_tool == (int)ConfigModeTools::CMT_PointSpacingProbe) {
							static constexpr int cid = 1;
							cgv::render::context& ctx = *get_context();
							last_measured_position = controller_poses[cid].col(3) + shape_offset(sphere_style_rhand.radius);
							auto num_points = point_server_ptr->count_points_in_sphere(last_measured_position, sphere_style_rhand.radius);
							int total_points = 0, max_lod_level = 0;
							// num_points refers to the numbers of each level within the sphere range
							for (int i = 0; i < num_points.size(); ++i) {
								if (num_points[i] > 0)
									max_lod_level = i; //implicit max due to iteration order
								total_points += num_points[i];
							}

							auto compute_density = [&](int num_points) {
								//std::cout << num_points << " point in sphere\n";
								float point_density = static_cast<double>(num_points) / (PI * std::pow(sphere_style_rhand.radius, 2.0));
								//std::cout << point_density << " point density\n";
								return point_density;
							};

							//std::cout << "Total\n";
							double total_point_density = compute_density(total_points);
							float total_point_spacing = std::sqrt(1.0 / total_point_density);
							//std::cout << total_point_spacing << " point spacing\n";

							//double l0_density = total_point_density / std::pow(2, max_lod_level);
							double l0_spacing = std::sqrt(1.0 / total_point_density) * std::pow(2, max_lod_level);
							//std::cout << "Point spacing computed for Level 0: " << l0_spacing << "\n";

							last_measured_l0_spacing = (float)l0_spacing;
							last_measured_point_density = (float)total_point_density;
							last_measured_point_spacing = total_point_spacing;

							//update text label
							std::array<char, 512> buff;
							std::snprintf(buff.data(), buff.size(), spacing_tool_template_str.data(), last_measured_position.x(), last_measured_position.y(), last_measured_position.z(), last_measured_point_density, last_measured_point_spacing, last_measured_l0_spacing);
							text_labels.update_label_text(spacing_tool_label_id, std::string(buff.data()));
							text_labels.place_label(spacing_tool_label_id,
								right_tool_label_offset, tool_label_ori, CS_RIGHT_CONTROLLER, LA_LEFT, tool_label_scale);
						}
					}
				}
			}
			set_tool_hand(1);
		}
		case cgv::gui::EID_KEY:
		{
			int trackpad_direction = 0; //1 for right or up and -1 for left or down
			//read out some buttons that need to be holded down for somthing to happen.
			//The state may have changed without noticing the application, e.g. a controller got disconnected before releasing a button and the button relase event is never triggered.
			{
				const vr::vr_kit_state* state = vr_view_ptr->get_current_vr_state();
				if (state) {
					if ((interaction_mode == (int)InteractionMode::LABELING) ||
						(interaction_mode == (int)InteractionMode::LABELING_2) ||
						(interaction_mode == (int)InteractionMode::LABELING_3) ||
						(interaction_mode == (int)InteractionMode::TELEPORT)) {
						grab_held[0] = (state->controller[0].button_flags & vr::VRF_GRIP) != 0;
						grab_held[1] = (state->controller[1].button_flags & vr::VRF_GRIP) != 0;
					}
					else {
						grab_held[0] = grab_held[1] = false;
					}
					is_scaling = grab_held[0] && grab_held[1];
					is_rotating_moving = grab_held[0] || grab_held[1];
				}
			}

			static const float angle = std::asin(1.f) / 3.f;
			cgv::gui::vr_key_event& vrke = static_cast<cgv::gui::vr_key_event&>(e);

			if (vrke.get_action() == cgv::gui::KA_RELEASE) {
				return true;
			}
			switch (vrke.get_key()) {
				// left-hand menu-equivalent key event: undo operation (labeling mode)
				// right-hand menu-equivalent key event: select second wireframe box point, copy points, apply spacing
				// Keep left VR_A free for future functionality.
			case vr::VR_MENU:
				if (vrke.get_controller_index() == 0) {
					if (is_labeling_mode(interaction_mode)) {
						// Block undo during an active session, commit or cancel it first
						if (session_in_progress()) {
							std::cout << "[Labeling] Undo blocked during active session. Commit or cancel it first." << std::endl;
							show_session_warning();
						}
						else {
							rollback_last_operation(*get_context());
						}
					}
				}
				if (vrke.get_controller_index() == 1)
				{
					if (is_labeling_mode(interaction_mode)) {
						// Right B / VR_MENU in labeling mode: increase instance counter
						instance_counter++;
						recompute_instance_label();
						std::cout << "Instance counter: " << instance_counter << std::endl;
					}
					else if ((InteractionMode)interaction_mode == InteractionMode::CONFIG) {
						apply_measured_spacing();
					}
					else if ((InteractionMode)interaction_mode == InteractionMode::TELEPORT) {
						// B button in TELEPORT: teleport to the selected set point
						teleport_to_selected_set_point();
					}
				}
				break;
			case vr::VR_A:
				if (vrke.get_controller_index() == 0)
				{
					// Left A / VR_A: toggle instance color visualization
					if (is_labeling_mode(interaction_mode)) {
						show_instance_colors = !show_instance_colors;
						// Update label to show VIS indicator
						if (instance_counter_label_id != (uint32_t)-1) {
							std::string text = "Instance: " + std::to_string(instance_counter);
							if (show_instance_colors) text += " [VIS]";
							text_labels.update_label_text(instance_counter_label_id, text);
							text_labels.place_label(instance_counter_label_id,
								left_tool_label_offset, tool_label_ori, CS_LEFT_CONTROLLER, LA_RIGHT, tool_label_scale);
						}
						std::cout << "Instance colors: " << (show_instance_colors ? "ON" : "OFF") << std::endl;
					}
				}
				else if (vrke.get_controller_index() == 1)
				{
					if (is_labeling_mode(interaction_mode)) {
						// Right A / VR_A in labeling mode: decrease instance counter (min 0)
						instance_counter = std::max(0, instance_counter - 1);
						recompute_instance_label();
						std::cout << "Instance counter: " << instance_counter << std::endl;
					}
					else if ((InteractionMode)interaction_mode == InteractionMode::CONFIG) {
						apply_measured_spacing();
					}
					else if ((InteractionMode)interaction_mode == InteractionMode::TELEPORT) {
						reset_to_table_view();
					}
				}
				break;
			case vr::VR_DPAD_LEFT:
				trackpad_direction = (trackpad_direction == 0) ? -1 : trackpad_direction;
			case vr::VR_DPAD_RIGHT:
				trackpad_direction = (trackpad_direction == 0) ? 1 : trackpad_direction;
				if (vrke.get_controller_index() == 1) {
					// Note: LABELING_3 Omega adjustment is handled by right stick SA_MOVE (auto-repeat).
					if ((InteractionMode)interaction_mode == InteractionMode::CONFIG) {
						if (source_point_cloud.get_nr_points() > 0)
						{
							source_point_cloud.ref_render_style().spacing += trackpad_direction*0.01;
							update_member(&source_point_cloud.ref_render_style().spacing);
							update_clod_parameters_label();
						}
					}
					else if (is_labeling_mode(interaction_mode)) {
						if (point_editing_tool == pallete_tool::PT_SELECTION) {
							//deselect points
							if (trackpad_direction == -1) { //press left for clear selection
								box_shaped_selection.clear_points();
								if (box_shaped_selection_is_constraint)
									point_server_ptr->clear_constraints();
							}
							else if (trackpad_direction == 1) {//press right to toggle constraint mode
								box_shaped_selection_is_constraint = !box_shaped_selection_is_constraint;
								update_controller_labels();
								if (box_shaped_selection_is_constraint) {
									point_server_ptr->set_constraint_box((GLint)point_label_group::PROTECTED_BIT, box_shaped_selection.box(), box_shaped_selection.translation(), box_shaped_selection.orientation(), true);
								}
								else {
									point_server_ptr->clear_constraints();
								}
							}
						}
						//palette_element_shapes[picked_sphere_index] = point_selection_shape != selection_shape::SS_NONE ? point_selection_shape : selection_shape::SS_SPHERE;
						//update_palette();
					}
					
				}
				else if (vrke.get_controller_index() == 0) {
					//left hand trackpad: left-right
					if (is_labeling_mode(interaction_mode) && (InteractionMode)interaction_mode != InteractionMode::LABELING_3) {
						//copy selection to clipboard
						if (trackpad_direction < 0) {
							auto& collected = collect_points(*this->get_context(), (int)point_label_group::SELECTED_BIT);
							auto& labels_ref = chunked_points.get_attribute(label_attribute_id);
							copy_points_to_clipboard(collected.first, collected.second, labels_ref.data<GLint>());
						}
					}
				}
				break;
			case vr::VR_DPAD_UP:
				trackpad_direction = (trackpad_direction == 0) ? 1 : trackpad_direction;
			case vr::VR_DPAD_DOWN:
				trackpad_direction = (trackpad_direction == 0) ? -1 : trackpad_direction;
				//switch interaction mode (left hand, only outside the labeling modes; there the mode is chosen in the palette)
				if (vrke.get_controller_index() == 0 && !is_labeling_mode(interaction_mode)) {
					if (!step_interaction_mode(trackpad_direction))
						break;
				}
				//move
				else if (vrke.get_controller_index() == 0 || vrke.get_controller_index() == 1) {
					move_tracking_origin(vrke.get_controller_index(), trackpad_direction);
				}

				break;
			case vr::VR_INPUT0:
				// Left stick click in TELEPORT: clear all set points
				if (vrke.get_controller_index() == 0 && (InteractionMode)interaction_mode == InteractionMode::TELEPORT) {
					teleport_set_points.clear();
					teleport_selected_sp = 0;
					std::cout << "[SP] All set points cleared." << std::endl;
					refresh_teleport_sp_label();
				}
				// Right stick click in LABELING (painter): commit the painting session
				if (vrke.get_controller_index() == 1 && (InteractionMode)interaction_mode == InteractionMode::LABELING) {
					painter_commit();
				}
				// Left stick click in LABELING (painter): cancel the painting session
				if (vrke.get_controller_index() == 0 && (InteractionMode)interaction_mode == InteractionMode::LABELING) {
					painter_cancel();
				}
				// Left stick click: cancel sculpt in LABELING_2
				if (vrke.get_controller_index() == 0 && (InteractionMode)interaction_mode == InteractionMode::LABELING_2) {
					if (point_editing_tool == pallete_tool::PT_BRUSH && sculpt_marker_applied) {
						point_server_ptr->ref_interaction_settings() = point_cloud_interaction_settings;
						point_server_ptr->ref_interaction_settings().enable_history = false;

						// Restore VISIBLE bit on all hidden points using marker
						GLint restore_visible = make_label(0, (uint32_t)point_label_group::VISIBLE);
						point_server_ptr->label_all_points(restore_visible, SCULPT_MARKER_BIT, 0, point_label_operation::OR);

						// Remove SCULPT_MARKER_BIT from all points
						GLint clear_marker = ~make_label(0, (uint32_t)SCULPT_MARKER_BIT);
						point_server_ptr->label_all_points(clear_marker, (GLint)point_label_group::GROUP_MASK, 0, point_label_operation::AND);

						// Add checkpoint so marker history entries are properly bounded
						if (point_cloud_interaction_settings.enable_history) {
							history_ptr->add_rollback_operation();
							UndoEntry _he; _he.is_cp = false;
							unified_undo_stack.push_back(std::move(_he));
						}

						sculpt_marker_applied = false;
						std::cout << "Sculpt cancelled: all points restored." << std::endl;
					}
				}
				// Left stick click: cancel CP session in LABELING_3
				if (vrke.get_controller_index() == 0 && (InteractionMode)interaction_mode == InteractionMode::LABELING_3) {
					// Restore preview labels to original values
					cp_restore_labels(cp_undo_buffer);
					cp_control_points.clear();
					cp_session_active = false;
					cp_clear_rays();
					cp_preview_dirty = false;
					std::cout << "[CP] Session cancelled: all control points discarded.\n";
				}
				// Right stick click: confirm sculpt label in LABELING_2
				if (vrke.get_controller_index() == 1 && (InteractionMode)interaction_mode == InteractionMode::LABELING_2) {
					if (point_editing_tool == pallete_tool::PT_BRUSH && sculpt_marker_applied) {
						// Check instance constraint before confirming
						if (!check_instance_constraint()) {
							std::cout << "[Sculpt] Confirmation blocked: instance " << instance_counter
								<< " is locked to a different semantic label." << std::endl;
							if (instance_warning_label_id != (uint32_t)-1) {
								text_labels.show_label(instance_warning_label_id);
								instance_warning_hide_time = std::chrono::steady_clock::now() + std::chrono::seconds(3);
							}
							break;
						}

						point_server_ptr->ref_interaction_settings() = point_cloud_interaction_settings;

						// Step 1: Label all currently VISIBLE points (history ON — records only the subset being labeled)
						point_server_ptr->label_all_points(picked_label, (GLint)point_label_group::VISIBLE, 0, point_label_operation::REPLACE);

						// Step 2: Restore VISIBLE bit on all hidden points (history OFF)
						point_server_ptr->ref_interaction_settings().enable_history = false;
						GLint restore_visible = make_label(0, (uint32_t)point_label_group::VISIBLE);
						point_server_ptr->label_all_points(restore_visible, SCULPT_MARKER_BIT, 0, point_label_operation::OR);

						// Step 3: Remove SCULPT_MARKER_BIT from all points (history OFF)
						GLint clear_marker = ~make_label(0, (uint32_t)SCULPT_MARKER_BIT);
						point_server_ptr->label_all_points(clear_marker, (GLint)point_label_group::GROUP_MASK, 0, point_label_operation::AND);

						// Checkpoint: undo will revert the REPLACE on the labeled subset
						if (point_cloud_interaction_settings.enable_history) {
							history_ptr->add_rollback_operation();
							UndoEntry _he; _he.is_cp = false;
							unified_undo_stack.push_back(std::move(_he));
						}

						// Register instance->semantic mapping
						if (instance_counter > 0 && picked_semantic_id > 0)
							instance_to_semantic[instance_counter] = picked_semantic_id;

						// Reset sculpt session state
						sculpt_marker_applied = false;

						std::cout << "Sculpt confirmed: labeled visible points with label " << picked_label
							<< " (instance " << instance_counter << ")" << std::endl;

						// Auto-increment instance counter for next sculpt
						instance_counter++;
						recompute_instance_label();
						std::cout << "Instance counter auto-incremented to: " << instance_counter << std::endl;
					}
				}
				// Right stick click: confirm CP session in LABELING_3 — keep preview labels
				if (vrke.get_controller_index() == 1 && (InteractionMode)interaction_mode == InteractionMode::LABELING_3) {
					if (!cp_control_points.empty()) {
						// a preview update may still be pending (throttled in init_frame); flush it
						// so the confirmed labels always match the latest control point set
						if (cp_preview_dirty)
							cp_update_preview();
						// Enforce instance-to-semantic constraint (same lock as LABELING / LABELING_2)
						if (!check_instance_constraint()) {
							std::cout << "[CP] Confirm blocked: instance " << instance_counter
								<< " already used with a different semantic label.\n";
							// Show warning pop-up for 3 seconds
							if (instance_warning_label_id != (uint32_t)-1) {
								text_labels.show_label(instance_warning_label_id);
								instance_warning_hide_time = std::chrono::steady_clock::now() + std::chrono::seconds(3);
							}
						}
						else {
						// Register instance->semantic mapping
						if (instance_counter > 0 && picked_semantic_id > 0)
							instance_to_semantic[instance_counter] = picked_semantic_id;

						// Labels are already written by cp_update_preview — just finalize
						cp_control_points.clear();
						cp_session_active = false;
						cp_preview_labels.clear();
						// Push CP session into the unified chronological undo stack
						{
							UndoEntry e;
							e.is_cp = true;
							e.cpu_labels = std::move(cp_undo_buffer);
							unified_undo_stack.push_back(std::move(e));
							cp_undo_buffer.clear();
						}
						cp_clear_rays();
						cp_preview_dirty = false;

						// Auto-increment instance counter for next session
						instance_counter++;
						recompute_instance_label();
						std::cout << "[CP] Session confirmed. Instance counter -> " << instance_counter << "\n";
						} // end else (instance constraint passed)
					}
					else {
						std::cout << "[CP] Nothing to confirm (no control points placed).\n";
					}
				}
				break;
			case vr::VR_GRIP: 
				{
					switch (interaction_mode) {
					case InteractionMode::LABELING_3:
					case InteractionMode::LABELING_2:
					case InteractionMode::LABELING:
					{
						if (point_editing_tool == pallete_tool::PT_BRUSH && vrke.get_controller_index() == 1) {
							switch (point_selection_shape) {
							case selection_shape::SS_PLANE: {
								plane_invert_selection = !plane_invert_selection;
								break;
							}
							/*case selection_shape::SS_CUBOID: {
								cube_rhand_flat = !cube_rhand_flat;
								break;
							}*/
							}
						}
						else if (point_editing_tool == pallete_tool::PT_SELECTION) {
							if (box_shaped_selection.phase() == box_selection_phase::SECOND_POINT_CONFIRMED)
							{
								box_shaped_selection_is_constraint = !box_shaped_selection_is_constraint;
								if (box_shaped_selection_is_constraint) {
									point_server_ptr->set_constraint_box((GLint)point_label_group::PROTECTED_BIT, box_shaped_selection.box(), box_shaped_selection.translation(), box_shaped_selection.orientation(), true);
								}
								else {
									point_server_ptr->clear_constraints();
								}
							}
						}
						break;
					}
					case  InteractionMode::TELEPORT:
					{
						// Grip in teleport mode grabs the cloud (handled by is_rotating_moving)
						break;
					}
					case InteractionMode::CONFIG : {
						// Only right controller grip toggles the config tool
						if (vrke.get_controller_index() == 1) {
							config_mode_tool = ((int)config_mode_tool + 1) % (int)ConfigModeTools::CMT_NUM_ENUMS;
							update_interaction_mode(InteractionMode::CONFIG);
						}
						break;
					}
					}
					break;
				}
			}
			break;
		}
	}

	if (e.get_kind() == cgv::gui::EID_STICK) {
		cgv::gui::vr_stick_event& vrse = static_cast<cgv::gui::vr_stick_event&>(e);
		// Rearm vertical stick actions only after returning to neutral.
		static int last_stick_y_direction[2] = { 0, 0 };
		// Rearm horizontal stick actions only after returning to neutral (right controller, labeling mode).
		static int last_stick_x_direction_r = 0;
		// left-hand controller: left-right touching event: adjusting size of selection primitive
		//                       up-down touching event: change interaction mode
		// right - hand controller : config mode : left - right touching : adjust point size
		//                           up-down touching event: move tracking origin
		if (vrse.get_controller_index() == 0)
		{
			if (vrse.get_action() == cgv::gui::SA_MOVE) {
				//clamp to -1.0, 1.0
				static constexpr float horizontal_threshold = 0.40f;
				static constexpr float vertical_threshold = 0.70f;
				
				// PAINTER / SCULPT: left stick left/right cycles the brush shape (edge-triggered)
				if (((InteractionMode)interaction_mode == InteractionMode::LABELING ||
					(InteractionMode)interaction_mode == InteractionMode::LABELING_2) &&
					point_editing_tool == pallete_tool::PT_BRUSH) {
					static int last_shape_x_l = 0;
					int x_dir = abs(vrse.get_x()) > horizontal_threshold ? (cgv::math::sign(vrse.get_x()) >= 0 ? 1 : -1) : 0;
					if (x_dir == 0) {
						last_shape_x_l = 0;
					}
					else if (x_dir != last_shape_x_l) {
						do {
							point_selection_shape = (selection_shape)((point_selection_shape + x_dir) % selection_shape::NUM_OF_SHAPES);
							if (point_selection_shape < 0)
								point_selection_shape = (selection_shape)(point_selection_shape + selection_shape::NUM_OF_SHAPES);
						} while (selection_shape_blacklist.find(point_selection_shape) != selection_shape_blacklist.end());
						last_shape_x_l = x_dir;
					}
				}

				if ((InteractionMode)interaction_mode == InteractionMode::CONFIG) {
					if (source_point_cloud.get_nr_points() > 0)
					{
						if (vrse.get_x() > 0 && vrse.get_y() < 0.5 && vrse.get_y() > -0.5)
						{
							source_point_cloud.ref_render_style().pointSize += 0.01;
							update_member(&source_point_cloud.ref_render_style().pointSize);
							// must be updated
							update_clod_parameters_label();
						}
						else if (vrse.get_x() < 0 && vrse.get_y() < 0.5 && vrse.get_y() > -0.5)
						{
							source_point_cloud.ref_render_style().pointSize -= 0.01;
							update_member(&source_point_cloud.ref_render_style().pointSize);
							update_clod_parameters_label();
						}
					}
				}

				// TELEPORT: left stick left/right cycles selected set point (edge-triggered)
				if ((InteractionMode)interaction_mode == InteractionMode::TELEPORT &&
					!teleport_set_points.empty()) {
					static int last_sp_x = 0;
					int x_dir = abs(vrse.get_x()) > horizontal_threshold
						? (cgv::math::sign(vrse.get_x()) >= 0 ? 1 : -1) : 0;
					if (x_dir == 0) {
						last_sp_x = 0;
					} else if (x_dir != last_sp_x) {
						int n = (int)teleport_set_points.size();
						teleport_selected_sp = (teleport_selected_sp + x_dir + n) % n;
						std::cout << "[SP] Selected SP " << (teleport_selected_sp + 1) << "/" << n << std::endl;
						refresh_teleport_sp_label();
						last_sp_x = x_dir;
					}
				}

				// LABELING_3: left stick left/right cycles selected CP parameter (edge-triggered)
				if ((InteractionMode)interaction_mode == InteractionMode::LABELING_3) {
					static int last_stick_x_l = 0;
					int x_dir_l = abs(vrse.get_x()) > horizontal_threshold
						? (cgv::math::sign(vrse.get_x()) >= 0 ? 1 : -1) : 0;
					if (x_dir_l == 0) {
						last_stick_x_l = 0;
					} else if (x_dir_l != last_stick_x_l) {
						cp_selected_param = (cp_selected_param + x_dir_l + 4) % 4;
						update_cp_params_label();
						last_stick_x_l = x_dir_l;
					}
				}

				// Vertical (up-down) movement: in the labeling modes move the tracking origin (auto-repeat while held),
				// otherwise change interaction mode (edge-triggered)
				int y_direction = abs(vrse.get_y()) > vertical_threshold ? (cgv::math::sign(vrse.get_y()) >= 0 ? 1 : -1) : 0;
				if (is_labeling_mode(interaction_mode)) {
					static auto last_move_time_l = std::chrono::steady_clock::now();
					static constexpr double move_repeat_interval_l = 0.15; // seconds between auto-repeat steps
					if (y_direction == 0) {
						last_stick_y_direction[0] = 0;
					}
					else {
						auto now = std::chrono::steady_clock::now();
						double elapsed = std::chrono::duration<double>(now - last_move_time_l).count();
						if (y_direction != last_stick_y_direction[0] || elapsed >= move_repeat_interval_l) {
							move_tracking_origin(0, y_direction);
							last_stick_y_direction[0] = y_direction;
							last_move_time_l = now;
						}
					}
				}
				else if (y_direction == 0) {
					last_stick_y_direction[0] = 0;
				}
				else if (y_direction != last_stick_y_direction[0]) {
					if (step_interaction_mode(y_direction))
						last_stick_y_direction[0] = y_direction;
				}
			}
		}
		// config mode: adjust the CLOD factor; teleport movement via up-down joystick
		if (vrse.get_controller_index() == 1)
		{
			if (vrse.get_action() == cgv::gui::SA_MOVE) {
				static constexpr float horizontal_threshold = 0.40f;
				static constexpr float vertical_threshold = 0.70f;
				
				// TELEPORT: right stick left/right changes background brightness in steps of 10%
				if ((InteractionMode)interaction_mode == InteractionMode::TELEPORT) {
					static auto last_bg_time = std::chrono::steady_clock::now();
					static constexpr double bg_repeat_interval = 0.20;
					int x_dir = abs(vrse.get_x()) > horizontal_threshold
						? (cgv::math::sign(vrse.get_x()) >= 0 ? 1 : -1) : 0;
					if (x_dir == 0) {
						last_stick_x_direction_r = 0;
					} else {
						auto now = std::chrono::steady_clock::now();
						double elapsed = std::chrono::duration<double>(now - last_bg_time).count();
						if (x_dir != last_stick_x_direction_r || elapsed >= bg_repeat_interval) {
							bg_brightness = cgv::math::clamp(bg_brightness + x_dir * 0.1f, 0.0f, 1.0f);
							get_context()->set_bg_color(bg_brightness, bg_brightness, bg_brightness, 1.0f);
							last_stick_x_direction_r = x_dir;
							last_bg_time = now;
							std::cout << "[BG] brightness = " << bg_brightness << "\n";
						}
					}
				}

				// Horizontal (left-right) movement: adjust point size or CLOD factor
				if ((InteractionMode)interaction_mode == InteractionMode::CONFIG) 
				{
					if (config_mode_tool == (int)ConfigModeTools::CMT_PointSpacingProbe) 
					{
						// adjust primitive size in spacing probe mode
						//zero if sub threashold otherwise sign(vrse.get_y())*1.f
						float x_factor = abs(vrse.get_x()) > horizontal_threshold ? (cgv::math::sign(vrse.get_x()) >= 0 ? 1.f : -1.f) : 0;
						sphere_style_rhand.radius += x_factor * radius_adjust_step;
						sphere_style_rhand.radius = std::max(0.f, sphere_style_rhand.radius);
					}
					else if (config_mode_tool == (int)ConfigModeTools::CMT_CLODParameters) 
					{
						if (source_point_cloud.get_nr_points() > 0)
						{
							if (vrse.get_x() > 0 && vrse.get_y() < 0.5 && vrse.get_y() > -0.5)
							{
								source_point_cloud.ref_render_style().CLOD += 0.01;
								update_member(&source_point_cloud.ref_render_style().CLOD);
								update_clod_parameters_label();
							}
							else if (vrse.get_x() < 0 && vrse.get_y() < 0.5 && vrse.get_y() > -0.5) {
								source_point_cloud.ref_render_style().CLOD -= 0.01;
								update_member(&source_point_cloud.ref_render_style().CLOD);
								update_clod_parameters_label();
							}
						}
					}
				}

				// LABELING_3: right stick left/right adjusts the currently selected CP parameter
				if ((InteractionMode)interaction_mode == InteractionMode::LABELING_3) {
					static auto last_param_time = std::chrono::steady_clock::now();
					static auto hold_start_time = std::chrono::steady_clock::now();
					static constexpr double param_repeat_interval = 0.08;
					// stick left increases, stick right decreases
					float x_factor = abs(vrse.get_x()) > horizontal_threshold ? (cgv::math::sign(vrse.get_x()) >= 0 ? -1.f : 1.f) : 0.f;
					if (x_factor == 0.f) {
						last_stick_x_direction_r = 0;
					} else {
						auto now = std::chrono::steady_clock::now();
						double elapsed = std::chrono::duration<double>(now - last_param_time).count();
						int x_dir = (int)x_factor;
						if (x_dir != last_stick_x_direction_r)
							hold_start_time = now;
						if (x_dir != last_stick_x_direction_r || elapsed >= param_repeat_interval) {
							// step grows logarithmically with the hold time and saturates at 10x after ~6 s
							const double held = std::chrono::duration<double>(now - hold_start_time).count();
							const float accel = (float)std::min(10.0, 1.0 + 9.0 * std::log1p(held) / std::log1p(6.0));
							// whole step multiples keep Omega on the tens and the alphas on the tenths
							x_factor *= std::ceil(accel);
							switch (cp_selected_param) {
								case 0: // Omega_max — step of 10
									cp_Omega_max = std::max(10.f, std::round((cp_Omega_max + x_factor * 10.f) / 10.f) * 10.f);
									break;
								case 1: // alpha_p — step of 0.1
									cp_alpha_p = std::max(0.f, std::round((cp_alpha_p + x_factor * 0.1f) * 10.f) / 10.f);
									break;
								case 2: // alpha_n — step of 0.1
									cp_alpha_n = std::max(0.f, std::round((cp_alpha_n + x_factor * 0.1f) * 10.f) / 10.f);
									break;
								case 3: // alpha_c — step of 0.1
									cp_alpha_c = std::max(0.f, std::round((cp_alpha_c + x_factor * 0.1f) * 10.f) / 10.f);
									break;
							}
							update_cp_params_label();
							if (cp_session_active && !cp_control_points.empty())
								cp_request_preview_update();
							last_stick_x_direction_r = x_dir;
							last_param_time = now;
						}
					}
				}

				// PAINTER / SCULPT: right stick left/right changes the brush size (left +, right -)
				if (is_labeling_mode(interaction_mode) && (InteractionMode)interaction_mode != InteractionMode::LABELING_3 &&
					point_editing_tool == pallete_tool::PT_BRUSH) {
					const float x_factor = abs(vrse.get_x()) > horizontal_threshold ? (cgv::math::sign(vrse.get_x()) >= 0 ? -1.f : 1.f) : 0.f;
					if (x_factor != 0.f) {
						switch (point_selection_shape) {
						case SS_SPHERE:
							sphere_style_rhand.radius = std::max(0.f, sphere_style_rhand.radius + x_factor * radius_adjust_step);
							break;
						case SS_CUBOID:
							cube_length = std::max(0.f, cube_length + x_factor * radius_adjust_step);
							cube_rhand = box3(vec3(-cube_length, -cube_length, -cube_length), vec3(cube_length, cube_length, cube_length));
							break;
						case SS_CONE:
							cone_height = std::max(0.005f, cone_height + x_factor * radius_adjust_step);
							break;
						case SS_CYLINDER:
							cylinder_radius = std::max(0.005f, cylinder_radius + x_factor * radius_adjust_step);
							cylinder_height = cylinder_radius * 3.0f; // maintain aspect ratio
							break;
						default:
							break;
						}
					}
				}

				// Box selection tool: right stick left clears the box, right toggles the constraint (edge-triggered)
				if (is_labeling_mode(interaction_mode) && (InteractionMode)interaction_mode != InteractionMode::LABELING_3 &&
					point_editing_tool == pallete_tool::PT_SELECTION) {
					int x_direction = abs(vrse.get_x()) > horizontal_threshold ? (cgv::math::sign(vrse.get_x()) >= 0 ? 1 : -1) : 0;
					if (x_direction == 0) {
						last_stick_x_direction_r = 0;
					}
					else if (x_direction != last_stick_x_direction_r) {
						int trackpad_direction = x_direction;
						{
							if (trackpad_direction == -1) {
								box_shaped_selection.clear_points();
								if (box_shaped_selection_is_constraint)
									point_server_ptr->clear_constraints();
							}
							else if (trackpad_direction == 1) {
								box_shaped_selection_is_constraint = !box_shaped_selection_is_constraint;
								update_controller_labels();
								if (box_shaped_selection_is_constraint) {
									point_server_ptr->set_constraint_box((GLint)point_label_group::PROTECTED_BIT, box_shaped_selection.box(), box_shaped_selection.translation(), box_shaped_selection.orientation(), true);
								}
								else {
									point_server_ptr->clear_constraints();
								}
							}
						}
						last_stick_x_direction_r = x_direction;
					}
				}

				// Vertical (up-down) movement: move tracking origin (auto-repeat while held)
				int y_direction = abs(vrse.get_y()) > vertical_threshold ? (cgv::math::sign(vrse.get_y()) >= 0 ? 1 : -1) : 0;
				static auto last_move_time = std::chrono::steady_clock::now();
				static constexpr double move_repeat_interval = 0.15; // seconds between auto-repeat steps
				if (y_direction == 0) {
					last_stick_y_direction[1] = 0;
				}
				else {
					auto now = std::chrono::steady_clock::now();
					double elapsed = std::chrono::duration<double>(now - last_move_time).count();
					if (y_direction != last_stick_y_direction[1] || elapsed >= move_repeat_interval) {
						// Use the same approach as VR_DPAD_UP/DOWN handler
						move_tracking_origin(1, y_direction);
						last_stick_y_direction[1] = y_direction;
						last_move_time = now;
					}
				}
			}
		}
	}
	
	if (e.get_kind() == cgv::gui::EID_THROTTLE) {
		auto& te = static_cast<cgv::gui::vr_throttle_event&>(e);
		int ci = te.get_controller_index();
		float v = te.get_value();

		// Use axes[2] (trigger) directly from state to detect trigger threshold crossings
		// This avoids reacting to grip throttle events
		const vr::vr_kit_state* state = vr_view_ptr->get_current_vr_state();
		if (state) {
			float trigger_value = state->controller[ci].axes[2];
			if (last_throttle_state[ci] < throttle_threshold && trigger_value >= throttle_threshold) {
				on_throttle_threshold(ci, true);
			}
			else if (last_throttle_state[ci] >= throttle_threshold && trigger_value < throttle_threshold) {
				on_throttle_threshold(ci, false);
			}
			last_throttle_state[ci] = trigger_value;
		}
		return true;
	}
	return false;
}


void pointcloud_labeling_tool::on_throttle_threshold(const int ci, const bool low_high) {

	auto& chunked_points = point_server_ptr->ref_chunks();

	// the tool members (offset, shape poses) describe the hand of this trigger while it is handled, then switch back to the right hand
	struct tool_hand_restore {
		pointcloud_labeling_tool* tool;
		~tool_hand_restore() { tool->set_tool_hand(1); }
	} restore_tool_hand{ this };
	if (hand_carries_tool(ci))
		set_tool_hand(ci);

	// trigger: a press on the tablet belongs to the menu until it is released
	if (ci == 0 || ci == 1) {
		if (low_high) {
			if (tablet_focus[ci]) {
				tablet_press(ci);
				return;
			}
			trigger_tool_active[ci] = true;
			if (hand_carries_tool(ci))
				last_tool_hand = ci;
		}
		else {
			if (tablet_captured[ci]) {
				tablet_release(ci);
				return;
			}
			trigger_tool_active[ci] = false;
		}
	}

	// Trigger press in LABELING_3: activate the ray of that hand
	if ((ci == 0 || ci == 1) && low_high && (InteractionMode)interaction_mode == InteractionMode::LABELING_3) {
		if (cp_knn_ready.load()) {
			cp_ray_active[ci] = true;
			cp_hit_valid[ci] = false;
		}
		else {
			std::cout << "[CP] KNN tree not ready yet, please wait.\n";
		}
		return;
	}

	// Left trigger in TELEPORT mode: toggle instant/set-point mode
	if (ci == 0 && low_high && (InteractionMode)interaction_mode == InteractionMode::TELEPORT) {
		teleport_sp_mode = !teleport_sp_mode;
		std::cout << "[SP] Mode: " << (teleport_sp_mode ? "SET-POINT" : "INSTANT") << std::endl;
		refresh_teleport_sp_label();
		update_controller_labels();
		return;
	}

	if (is_labeling_mode(interaction_mode)) {
		if (point_editing_tool == pallete_tool::PT_SELECTION) {
			if (ci == 0 || ci == 1) {
				if (low_high) {
					if (box_shaped_selection.phase() == box_selection_phase::NO_POINT_CONFIRMED) {
						box_owner_hand = ci;
						box_shaped_selection.phase() = box_selection_phase::FIRST_POINT_CONFIRMED;
						box_shaped_selection.update_orientation(true);
						box_shaped_selection.point(0) = cgv::math::pose_position(controller_poses[ci]) + shape_offset(0.f);

						box_shaped_selection.orientation() = quat(mat3(3, 3, vr_view_ptr->get_current_vr_state()->controller[1 - ci].pose));
						box_shaped_selection.update_selection();
					}
					else if (box_shaped_selection.phase() == box_selection_phase::SECOND_POINT_CONFIRMED && selection_touched_corner == -1) {
						box_shaped_selection.phase() = box_selection_phase::NO_POINT_CONFIRMED;
						if (box_shaped_selection_is_constraint)
							point_server_ptr->clear_constraints();
					}
				}
				else {
					if (box_shaped_selection.phase() == box_selection_phase::FIRST_POINT_CONFIRMED && ci == box_owner_hand) {
						box_shaped_selection.phase() = box_selection_phase::SECOND_POINT_CONFIRMED;
						box_shaped_selection.update_orientation(false);
						if (box_shaped_selection_is_constraint)
							point_server_ptr->set_constraint_box((GLint)point_label_group::PROTECTED_BIT, box_shaped_selection.box(), box_shaped_selection.translation(), box_shaped_selection.orientation(), true);

					}
				}
			}
		}
	}
	else if ((InteractionMode)interaction_mode == InteractionMode::CONFIG) {
		if (low_high) {
			// print pose information of right controller
			const float* position_ptr = vr_view_ptr->get_current_vr_state()->controller[ci].pose + 9;
			//std::cout << position_ptr[0] << "," << position_ptr[1] << "," << position_ptr[2] << "\n";
		}
	}

	// !low_high means release the trigger
	if (!low_high) {
		// Reset incrop/outpaint edge detection flags on trigger release
		if (ci == 0 || ci == 1) {
			sculpt_incrop_triggered[ci] = false;
			painter_outpaint_triggered[ci] = false;
		}

		// Strokes are not checkpointed on trigger release: the painting session is one undo step set by commit.
		
		if (ci == 1 && (InteractionMode)interaction_mode == InteractionMode::TELEPORT) {
			if (!is_rotating_moving) {
				const vr::vr_kit_state* state_ptr = vr_view_ptr->get_current_vr_state();
				vec3 ray_origin, ray_direction;
				state_ptr->controller[1].put_ray(&ray_origin(0), &ray_direction(0));
				if (teleport_sp_mode) {
					// Place a set point — reuse the destination the trigger-held frame already computed
					if (draw_teleport_destination) {
						// Convert world-space hit to local cloud space so SP follows cloud transforms
						mat4 world_to_local = inv(point_server_ptr->get_point_cloud_model_transform());
						vec4 local_pos4 = world_to_local * vec4(teleport_destination_point, 1.0f);
						SetPoint sp; sp.local_position = vec3(local_pos4.x(), local_pos4.y(), local_pos4.z()); sp.hit_t = teleport_destination_t;
						teleport_set_points.push_back(sp);
						teleport_selected_sp = (int)teleport_set_points.size() - 1;
						std::cout << "[SP] Added set point " << teleport_set_points.size() << std::endl;
						refresh_teleport_sp_label();
					}
				} else {
					// Instant teleport as before
					teleport_ray(ray_direction, ray_origin, teleport_ray_radius);
				}
			}
			draw_teleport_destination = false;
		}

		// LABELING_3: on trigger release, place or delete a control point
		if ((ci == 0 || ci == 1) && (InteractionMode)interaction_mode == InteractionMode::LABELING_3 && cp_ray_active[ci]) {
			if (cp_hit_valid[ci]) {
				// Transform hit point from world space to model (point cloud local) space
				mat4 inv_model = cgv::math::inv(concat_mat);
				vec4 hp4 = inv_model * cp_hit_point[ci].lift();
				vec3 hit_model = vec3(hp4.x(), hp4.y(), hp4.z());

				if (!cp_subtractive_mode) {
					// ADD: find closest point to hit location via ANN tree
					point_cloud_types::Idx closest_idx = -1;
					if (cp_knn_ready.load()) {
						std::lock_guard<std::mutex> ann_lock(cp_ann_mutex);
						closest_idx = cp_ann_tree.find_closest(hit_model);
					}
					if (closest_idx >= 0 && (size_t)closest_idx < source_point_cloud.get_nr_points()) {
						ControlPoint cp;
						cp.point_index = (uint32_t)closest_idx;
						cp.label = picked_label;
						cp_control_points.push_back(cp);
						cp_session_active = true;
						std::cout << "[CP] Added CP " << cp_control_points.size()
							<< " at point " << closest_idx << " label " << picked_label << "\n";
						cp_request_preview_update();
					}
				}
				else {
					// DELETE: find the closest existing CP to the hit point (in model space)
					if (!cp_control_points.empty()) {
						float best_dist = std::numeric_limits<float>::infinity();
						int best_idx = -1;
						for (int i = 0; i < (int)cp_control_points.size(); ++i) {
							uint32_t pid = cp_control_points[i].point_index;
							if ((size_t)pid >= source_point_cloud.get_nr_points()) continue;
							const vec3& pos = source_point_cloud.pnt(pid);
							float d = length(pos - hit_model);
							if (d < best_dist) {
								best_dist = d;
								best_idx = i;
							}
						}
						if (best_idx >= 0) {
							std::cout << "[CP] Deleted CP " << best_idx << "\n";
							cp_control_points.erase(cp_control_points.begin() + best_idx);
							if (cp_control_points.empty()) cp_session_active = false;
							cp_request_preview_update();
						}
					}
				}
			}
			cp_ray_active[ci] = false;
			cp_hit_valid[ci] = false;
			if (cp_hover_index >= 0) {
				cp_hover_index = -1;
				cp_request_preview_update();
			}
		}
	}
}

void pointcloud_labeling_tool::on_registration_tool_load_point_cloud() {
	std::string fn = cgv::gui::file_open_dialog("source point cloud(*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd)", "Point cloud files:*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd;");
	if (fn.empty())
		return;
	auto* pc_ptr = point_cloud_registration.get_point_cloud();
	if (pc_ptr) {
		point_cloud_registration.ref_scale() = 1.f;
		pc_ptr->read(fn);
		if (!pc_ptr->has_colors()) {
			pc_ptr->create_colors();
			for (int i = 0; i < pc_ptr->get_nr_points(); ++i)
				pc_ptr->clr(i) = rgb8(10, 240, 10);
		}
	}
}

void pointcloud_labeling_tool::on_auto_pilot_load_path()
{
	std::string fn = cgv::gui::file_open_dialog("txt file with path(*.txt;*)", "Path Files:*.*");
	if (fn.empty())
		return;
	std::string data;
	if (!cgv::utils::file::read(fn, data)) {
		std::cerr << "on_auto_pilot_load_path: failed reading data from file: " << fn << '\n';
		return;
	}

	std::istringstream f(data);
	std::string line;

	std::vector<vec3> way_points;

	int line_counter = 0;

	while (!f.eof()) {
		++line_counter;
		std::getline(f, line); 	//read a line
		std::istringstream l(line);
		std::string sym;

		vec3 position;

		bool valid = true;
		bool error = false;
		for (int i = 0; i < 3; ++i) {
			if (!l.eof()) {
				getline(l, sym, ',');
			}
			else {
				valid = false;
				error = true;
				break;
			}
			if (sym.size() > 0)
				position[i] = stod(sym);
			else {
				valid = false;
				if (i > 0)
					error = true;
				break;
			}
		}
		if (valid)
			way_points.push_back(position);
		else if (error)
			std::cerr << "error on line " << line_counter << "\n";
	}

	automated_navigation.path.swap(way_points);
}

void pointcloud_labeling_tool::on_set_reduce_cpu_time_watch_file()
{
	reduce_cpu_time_watch_file_name = cgv::gui::file_save_dialog("txt file(*.txt;*.log)", "Time log files:*.log;*.txt");
	if (reduce_cpu_time_watch_file_name.empty())
		return;
	if (reduce_cpu_watch_file_ptr) {
		reduce_cpu_watch_file_ptr->close();
	}
	reduce_cpu_watch_file_ptr = std::make_unique<std::ofstream>(reduce_cpu_time_watch_file_name);
	update_views(&reduce_cpu_time_watch_file_name);
}

void pointcloud_labeling_tool::on_set_reduce_gpu_time_watch_file()
{
	reduce_time_watch_file_name = cgv::gui::file_save_dialog("txt file(*.txt;*.log)", "Time log files:*.log;*.txt");
	if (reduce_time_watch_file_name.empty())
		return;
	if (reduce_watch_file_ptr) {
		reduce_watch_file_ptr->close();
	}
	reduce_watch_file_ptr = std::make_unique<std::ofstream>(reduce_time_watch_file_name);
	update_views(&reduce_time_watch_file_name);
}

void pointcloud_labeling_tool::on_set_labeling_cpu_time_watch_file()
{
	labeling_cpu_watch_file_name = cgv::gui::file_save_dialog("txt file(*.txt;*.log)", "Time log files:*.log;*.txt");
	if (labeling_cpu_watch_file_name.empty())
		return;
	if (labeling_cpu_watch_file_ptr) {
		labeling_cpu_watch_file_ptr->close();
	}
	labeling_cpu_watch_file_ptr = std::make_unique<std::ofstream>(labeling_cpu_watch_file_name);
	update_views(&labeling_cpu_watch_file_name);
}

void pointcloud_labeling_tool::on_set_draw_time_watch_file()
{
	//reused for draw and reduce
	draw_time_watch_file_name = cgv::gui::file_save_dialog("txt file(*.txt;*.log)", "Time log files:*.log;*.txt");
	if (draw_time_watch_file_name.empty())
		return;
	if (draw_watch_file_ptr) {
		draw_watch_file_ptr->close();
	}
	draw_watch_file_ptr = std::make_unique<std::ofstream>(draw_time_watch_file_name);
	update_views(&draw_time_watch_file_name);
}

void pointcloud_labeling_tool::on_set_labeling_time_watch_file()
{
	labeling_time_watch_file_name = cgv::gui::file_save_dialog("txt file(*.txt;*.log)", "Time log files:*.log;*.txt");
	if (labeling_time_watch_file_name.empty())
		return;
	if (labeling_watch_file_ptr){
		labeling_watch_file_ptr->close();
	}
	labeling_watch_file_ptr = std::make_unique<std::ofstream>(labeling_time_watch_file_name);
	update_views(&labeling_time_watch_file_name);
}

void pointcloud_labeling_tool::on_set_fps_watch_file()
{
	fps_watch_file_name = cgv::gui::file_save_dialog("txt file(*.txt;*.log)", "FPS log files:*.log;*.txt");
	if (fps_watch_file_name.empty())
		return;
	if (fps_watch_file_ptr) {
		fps_watch_file_ptr->close();
	}
	fps_watch_file_ptr = std::make_unique<std::ofstream>(fps_watch_file_name);
	update_views(&fps_watch_file_name);
}

void pointcloud_labeling_tool::on_update_gui()
{
	post_recreate_gui();
}

void pointcloud_labeling_tool::timer_event(double t, double dt) {

	if (use_autopilot) {
		const float* pose = vr_view_ptr->get_current_vr_state()->hmd.pose;
		vec3 hmd_position = vec3(pose[9], pose[10], pose[11]);

		if (navigation_is_controller_path) {
			const float* controller_position_ptr = vr_view_ptr->get_current_vr_state()->controller[navigation_selected_controller].pose + 9;
			vec3 controller_tip_position = vec3(controller_position_ptr[0], controller_position_ptr[1], controller_position_ptr[2]) + curr_offset_rhand;
			vec3 new_controller_position = automated_navigation.next_position(controller_tip_position, dt);
			vec3 tracking_origin = vr_view_ptr->get_tracking_origin() + new_controller_position - controller_tip_position;
			vr_view_ptr->set_tracking_origin(tracking_origin);
		}
		else {
			vec3 new_hmd_position = automated_navigation.next_position(hmd_position, dt);

			vec3 tracking_origin = vr_view_ptr->get_tracking_origin() + new_hmd_position - hmd_position;
			vr_view_ptr->set_tracking_origin(tracking_origin);
		}

	}

	// Auto-hide instance constraint warning after 3 seconds
	if (instance_warning_label_id != (uint32_t)-1) {
		if (std::chrono::steady_clock::now() >= instance_warning_hide_time) {
			text_labels.hide_label(instance_warning_label_id);
		}
	}
	// Auto-hide session-active mode-change warning after 3 seconds
	if (session_warning_label_id != (uint32_t)-1) {
		if (std::chrono::steady_clock::now() >= session_warning_hide_time) {
			text_labels.hide_label(session_warning_label_id);
		}
	}


}

/// a quick test that enables to label the point cloud without a VR device 
void pointcloud_labeling_tool::test_labeling_of_points() {
	point_server_ptr->ref_interaction_settings() = point_cloud_interaction_settings;
	point_server_ptr->label_points_in_sphere((int)point_label_group::SELECTED_BIT, (int)point_label_group::GROUP_MASK, 0, vec3(0), radius_for_test_labeling, point_label_operation::REPLACE);
}

void pointcloud_labeling_tool::test_moving_points()
{
	static bool build_shader = true;
	static shader_program prog;

	auto& chunked_points = point_server_ptr->ref_chunks();

	if (chunked_points.num_chunks() == 0) {
		std::cerr << "test_moving_points: there are no points to move!\n";
		return;
	}

	vec3 point_move = vec3(preparation_settings.chunk_cube_size*0.34);

	context& ctx = *this->get_context();

	if (build_shader) {
		prog.create(ctx);
		prog.attach_file(ctx, "point_cloud_chunk.glsl", cgv::render::ST_COMPUTE);
		shaderCheckError(prog, "point_cloud_chunk.glsl");
		prog.attach_file(ctx, "point_moving_test.glcs", cgv::render::ST_COMPUTE);
		shaderCheckError(prog, "point_moving_test.glcs");

		prog.link(ctx);
		build_shader = false;
	}

	auto& swapping_chunk = chunked_points.swapping_chunk();
	swapping_chunk.resize_reserved(chunked_points.num_points());
	swapping_chunk.upload_to_buffers();
	
	constexpr int chunk_meta_pos = 29;
	constexpr int chunk_b_meta_pos = 30, chunk_b_points_pos = 10, chunk_b_index_pos = 11;

	//set uniforms bind buffers
	mat4 float_model_matrix = concat_mat;
	mat4 inv_float_model_matrix = inv(concat_mat);
	//glBindBufferBase(GL_SHADER_STORAGE_BUFFER, points_pos, input_buffer);
	prog.set_uniform(ctx, "model_transform", float_model_matrix, true);
	prog.set_uniform(ctx, "inv_model_transform", inv_float_model_matrix, true);
	prog.set_uniform(ctx, "move", point_move);
	glBindBufferBase(GL_SHADER_STORAGE_BUFFER, label_shader_manager::labels_pos, chunked_points.get_attribute(label_attribute_id).buffer_name());

	//bind chunk b buffers
	glBindBufferBase(GL_SHADER_STORAGE_BUFFER, chunk_b_index_pos, swapping_chunk.id_buffer());
	glBindBufferBase(GL_SHADER_STORAGE_BUFFER, chunk_b_points_pos, swapping_chunk.point_buffer());
	glBindBufferBase(GL_SHADER_STORAGE_BUFFER, chunk_b_meta_pos, swapping_chunk.meta_buffer());
	
	swapping_chunk.device_buffers_changed() = true;
	
	prog.enable(ctx);

	for (auto& index_chunk_pair : chunked_points) {
		auto& ch = *index_chunk_pair.second;

		if (ch.size() > 0) {
			auto num_points_in_chunk = ch.size();
			glBindBufferBase(GL_SHADER_STORAGE_BUFFER, label_shader_manager::point_id_pos, ch.id_buffer());
			glBindBufferBase(GL_SHADER_STORAGE_BUFFER, label_shader_manager::points_pos, ch.point_buffer());
			glBindBufferBase(GL_SHADER_STORAGE_BUFFER, chunk_meta_pos, ch.meta_buffer());
			prog.set_uniform(ctx, "batch_size", (GLint)num_points_in_chunk, true);
			prog.set_uniform(ctx, "batch_offset", (GLint)0, true);
			glDispatchCompute((num_points_in_chunk / 128) + 1, 1, 1);

			ch.device_buffers_changed() = true;
		}
	}
	// synchronize
	glMemoryBarrier(GL_ALL_BARRIER_BITS);
	prog.disable(ctx);

	chunked_points.distribute_global_chunk();
}

void pointcloud_labeling_tool::test_fill_clipboard()
{
	point_cloud tmp;
	std::string fn = cgv::gui::file_open_dialog("source point cloud(*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las)", "Point cloud files:*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;");
	if (fn.empty())
		return;

	//read new pointcloud	
	tmp.read(fn);
	tmp.create_colors();

	std::vector<indexed_point> i_lod_points(tmp.get_nr_points());
	int nr_points = i_lod_points.size();
	std::vector<GLint> labels(nr_points);

	for (int i = 0; i < nr_points; ++i) {
		indexed_point p;
		p.position() = tmp.pnt(i);
		p.color() = tmp.clr(i);
		p.index = i;
		i_lod_points[i] = p;
		if (tmp.has_labels())
			labels[i] = tmp.label(i);
		else
			labels[i] = make_label(0, point_label_group::VISIBLE);
	}

	auto& lod_generator = cgv::pointcloud::octree::ref_octree_lod_generator<pct::indexed_point>();
	i_lod_points = lod_generator.generate_lods(i_lod_points);

	std::vector<LODPoint> lod_points(i_lod_points.size());
	std::vector<GLuint> point_ids(i_lod_points.size());
	int nr_lod_points = lod_points.size();
	for (int i = 0; i < nr_points; ++i) {
		lod_points[i] = i_lod_points[i];
		point_ids[i] = i_lod_points[i].index;
	}
	for (int i = 0; i < clipboard_ptr->get_max_size(); ++i) {
		copy_points_to_clipboard(lod_points, point_ids, labels.data());
	}
}

void pointcloud_labeling_tool::push_points(cgv::render::context& ctx, const selection_shape& shape) {
	// define buffer space for chunk a
	constexpr int points_pos = 1, index_pos = 2, labels_pos = 6, point_id_pos = 4, chunk_meta_pos = 29;
	// define buffer space for chunk b
	constexpr int chunk_b_meta_pos = 30, chunk_b_points_pos = 10, chunk_b_index_pos = 11;
	
	if (label_attribute_id == -1)
		return;

	auto& label_shaders = ref_label_shader_manager(ctx);
	auto& push_prog = label_shaders.get_pushing_tool(shape);
	
	std::vector<std::pair<const ivec3, chunk<LODPoint>*>> chunks;
	
	auto& chunked_points = point_server_ptr->ref_chunks();

	switch (shape) {
	case selection_shape::SS_SPHERE: {
		float radius = sphere_style_rhand.radius;
		float scaled_radius = radius / (point_server_ptr->ref_point_cloud_scale());
		dmat4& concat_trans = concat_mat;
		vec3 position = cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(radius);

		// find affected chunks
		vec4 position_in_model_space = inv(concat_trans) * dvec4(position.lift());
		vec3 position_in_model_space3 = vec3(position_in_model_space.x(), position_in_model_space.y(), position_in_model_space.z());
		chunked_points.intersect_sphere(position_in_model_space3, scaled_radius, chunks);
		// set specific uniforms
		vec4 selection_enclosing_sphere = vec4(position.x(), position.y(), position.z(), radius);
		push_prog.set_uniform(ctx, "selection_enclosing_sphere", selection_enclosing_sphere);
		break;
	}
	case selection_shape::SS_CUBOID: {
		dmat4& concat_trans = concat_mat;
		box3 box = cube_rhand;

		vec3 position = cgv::math::pose_position(controller_poses[point_selection_hand]) + shape_offset(box.get_extent().z()*0.5f);
		vec4 position_in_model_space = inv(concat_trans) * dvec4(position.lift());
		vec3 position_in_model_space3 = vec3(position_in_model_space.x(), position_in_model_space.y(), position_in_model_space.z());
		
		float scaled_radius = length(box.get_extent()) / (point_server_ptr->ref_point_cloud_scale());

		push_prog.set_uniform(ctx, "aabb_min_p", box.get_min_pnt());
		push_prog.set_uniform(ctx, "aabb_max_p", box.get_max_pnt());
		push_prog.set_uniform(ctx, "selection_box_translation", position.lift(),true);
		push_prog.set_uniform(ctx, "selection_box_rotation", cube_orientation_rhand,true);
		chunked_points.intersect_sphere(position_in_model_space3, scaled_radius, chunks); //use sphere intersection for now
		break;
	}
	default:
		std::cerr << "called push_points(..) with an unsupported shape parameter\n";
		return;
	}
	//set uniforms bind buffers
	mat4 float_model_matrix = concat_mat;
	mat4 inv_float_model_matrix = inv(concat_mat);
	//glBindBufferBase(GL_SHADER_STORAGE_BUFFER, points_pos, input_buffer);
	push_prog.set_uniform(ctx,"model_transform", float_model_matrix, true);
	push_prog.set_uniform(ctx,"inv_model_transform", inv_float_model_matrix, true);
	glBindBufferBase(GL_SHADER_STORAGE_BUFFER, labels_pos, chunked_points.get_attribute(label_attribute_id).buffer_name());
	
	//bind chunk b buffers
	auto& swapping_chunk = chunked_points.swapping_chunk();
	glBindBufferBase(GL_SHADER_STORAGE_BUFFER, chunk_b_points_pos, swapping_chunk.point_buffer());
	glBindBufferBase(GL_SHADER_STORAGE_BUFFER, chunk_b_meta_pos, swapping_chunk.meta_buffer());
	glBindBufferBase(GL_SHADER_STORAGE_BUFFER, chunk_b_index_pos, swapping_chunk.id_buffer());
	
	//mark buffer as changed
	swapping_chunk.device_buffers_changed() = true;

	//run push shader
	push_prog.enable(ctx);

	//run computation on non empty chunks
	for (auto index_chunk_pair : chunks) {
		auto& ch = *index_chunk_pair.second;
		if (ch.size() > 0) {
			auto num_points_in_chunk = ch.size();
			//bind chunk buffers
			glBindBufferBase(GL_SHADER_STORAGE_BUFFER, point_id_pos, ch.id_buffer());
			glBindBufferBase(GL_SHADER_STORAGE_BUFFER, points_pos, ch.point_buffer());
			glBindBufferBase(GL_SHADER_STORAGE_BUFFER, chunk_meta_pos, ch.meta_buffer());
			push_prog.set_uniform(ctx, "batch_size", (GLint)num_points_in_chunk, true);
			push_prog.set_uniform(ctx, "batch_offset", (GLint) 0, true);
			glDispatchCompute((num_points_in_chunk / 128) + 1, 1, 1);

			//mark changed chunks
			ch.device_buffers_changed() = true;
		}
	}
	// synchronize
	glMemoryBarrier(GL_ALL_BARRIER_BITS);
	push_prog.disable(ctx);
	//relocated points that crossed chunk borders
	chunked_points.distribute_global_chunk();
}

///
void pointcloud_labeling_tool::on_rollback_cb() {
	rollback_last_operation(*get_context());
}

void pointcloud_labeling_tool::recompute_instance_label() {
	// Special labels (delete/clear with semantic_id <= 0) bypass instance encoding entirely
	if (picked_semantic_id <= 0) {
		// Don't modify picked_label — keep whatever was set by palette selection
		// Just update the instance counter display
		if (instance_counter_label_id != (uint32_t)-1) {
			std::string text = "Instance: " + std::to_string(instance_counter);
			if (show_instance_colors) text += " [VIS]";
			text_labels.update_label_text(instance_counter_label_id, text);
			text_labels.place_label(instance_counter_label_id,
				left_tool_label_offset, tool_label_ori, CS_LEFT_CONTROLLER, LA_RIGHT, tool_label_scale);
		}
		{
			int disp_id = palette.get_instance_display_id();
			if (palette.object_id_is_valid(disp_id))
				palette.set_label_text(disp_id, std::to_string(instance_counter));
		}
		refresh_instance_button();
		cp_sync_session_label();
		return;
	}
	// Combine instance and semantic into the label value
	// Encoding: combined_id = semantic * multiplier + instance (instance 0 = no instance distinction)
	int combined_id = picked_semantic_id * instance_multiplier + instance_counter;
	picked_label = make_label(combined_id, point_label_group::VISIBLE);
	// Update the instance counter display if available
	if (instance_counter_label_id != (uint32_t)-1) {
		std::string text = "Instance: " + std::to_string(instance_counter);
		if (show_instance_colors) text += " [VIS]";
		text_labels.update_label_text(instance_counter_label_id, text);
		text_labels.place_label(instance_counter_label_id,
			left_tool_label_offset, tool_label_ori, CS_LEFT_CONTROLLER, LA_RIGHT, tool_label_scale);
	}
	{
		int disp_id = palette.get_instance_display_id();
		if (palette.object_id_is_valid(disp_id))
			palette.set_label_text(disp_id, std::to_string(instance_counter));
	}
	refresh_instance_button();
	// keep a running control point session on the freshly computed label
	cp_sync_session_label();
}

void pointcloud_labeling_tool::refresh_instance_button()
{
	const int id = palette.get_instance_display_id();
	if (!palette.object_id_is_valid(id))
		return;
	// same colour as the instance view of clod_point_labels.glvs: golden ratio hue of the instance id
	rgba color(0.7f, 0.7f, 0.7f, 1.0f);
	const int instance_id = (instance_multiplier > 0) ? (instance_counter % instance_multiplier) : 0;
	if (instance_id > 0) {
		const float hue = std::fmod((float)instance_id * 0.618033988f, 1.0f);
		const float saturation = 0.8f, value = 0.9f;
		const float offsets[3] = { 0.f, 4.f, 2.f };
		float channel[3];
		for (int c = 0; c < 3; ++c) {
			const float k = std::fmod(hue * 6.f + offsets[c], 6.f);
			const float t = std::min(std::max(std::abs(k - 3.f) - 1.f, 0.f), 1.f);
			channel[c] = value * (1.f - saturation + saturation * t);
		}
		color = rgba(channel[0], channel[1], channel[2], 1.0f);
	}
	if (palette.object_color(id) == color)
		return;
	palette.object_color(id) = color;
	palette.set_object_label_color(id, color);
	palette.set_palette_changed();
}

bool pointcloud_labeling_tool::session_in_progress() const
{
	switch ((InteractionMode)interaction_mode) {
	case InteractionMode::LABELING:   return painter_session_active;
	case InteractionMode::LABELING_2: return sculpt_marker_applied;
	case InteractionMode::LABELING_3: return cp_session_active;
	default: return false;
	}
}

void pointcloud_labeling_tool::show_session_warning()
{
	if (session_warning_label_id == (uint32_t)-1)
		return;
	text_labels.show_label(session_warning_label_id);
	session_warning_hide_time = std::chrono::steady_clock::now() + std::chrono::seconds(3);
}

bool pointcloud_labeling_tool::painter_commit()
{
	if (!painter_session_active)
		return false;
	if (point_cloud_interaction_settings.enable_history) {
		history_ptr->add_rollback_operation();
		UndoEntry entry; entry.is_cp = false;
		unified_undo_stack.push_back(std::move(entry));
	}
	painter_session_active = false;
	instance_counter++;
	recompute_instance_label();
	std::cout << "Painting committed. Instance counter -> " << instance_counter << std::endl;
	return true;
}

bool pointcloud_labeling_tool::painter_cancel()
{
	if (!painter_session_active)
		return false;
	// no checkpoint was set during the session, so this reverts every stroke of it
	if (point_cloud_interaction_settings.enable_history)
		history_ptr->rollback_last_operation(*get_context());
	instance_to_semantic = painter_session_instance_map;
	painter_session_active = false;
	std::cout << "Painting cancelled: strokes reverted." << std::endl;
	return true;
}

bool pointcloud_labeling_tool::check_instance_constraint() const {
	// Instance 0 means "no instance annotation" - always allowed
	if (instance_counter == 0)
		return true;
	// Special labels (delete/default with semantic_id <= 0) bypass constraint
	if (picked_semantic_id <= 0)
		return true;
	auto it = instance_to_semantic.find(instance_counter);
	if (it != instance_to_semantic.end() && it->second != picked_semantic_id) {
		std::cout << "[Instance Constraint] Instance " << instance_counter
			<< " is already tied to semantic label " << it->second
			<< ". Cannot paint with semantic " << picked_semantic_id << ".\n";
		return false;
	}
	return true;
}

///
void pointcloud_labeling_tool::stream_help(std::ostream & os)
{
}
void pointcloud_labeling_tool::update_help_labels(const InteractionMode mode) {
	//hide both labels
	for (int i = 0; i < 2; ++i) {
		if (li_help[i] != -1)
			text_labels.hide_label(li_help[i]);
	}
	
	//set labels for the given interaction mode
	//li_help[help_label_ci] = tool_help_label_id[mode][1];
	li_help[0] = tool_help_label_id[mode][0];
	li_help[1] = tool_help_label_id[mode][1];
	allways_show_controller_label[0] = tool_help_label_allways_drawn[mode][0];
	allways_show_controller_label[1] = tool_help_label_allways_drawn[mode][1];
}
void pointcloud_labeling_tool::update_controller_labels()
{
	// Validate interaction_mode bounds to prevent out-of-range access
	int safe_interaction_mode = interaction_mode;
	if (safe_interaction_mode < 0 || safe_interaction_mode >= (int)NUM_OF_INTERACTIONS) {
		safe_interaction_mode = (int)InteractionMode::TELEPORT;
		interaction_mode = safe_interaction_mode;
	}

	auto default_settings = [this, safe_interaction_mode](int ci, int p) {
		if (safe_interaction_mode >= 0 && safe_interaction_mode < (int)NUM_OF_INTERACTIONS &&
			controller_label_variants[ci][safe_interaction_mode][p].size() > 0) {
			this->controller_labels[ci].set_active((controller_label_placement)p, controller_label_variants[ci][safe_interaction_mode][p][0]);
		}
		else {
			this->controller_labels[ci].set_active((controller_label_placement)p, -1);
		}
	};

	//right controller's button labels
	for (int ci = 0; ci < 2; ++ci) {
		for (int p = 0; p < CLP_NUM_LABEL_PLACEMENTS; ++p) {
			switch (safe_interaction_mode) {
			case InteractionMode::LABELING_3:
			case InteractionMode::LABELING_2:
			case InteractionMode::LABELING: {
				if (p == CLP_GRIP && ci == 1) {
					/*if (point_editing_tool == pallete_tool::PT_PASTE) {
						controller_labels[ci].set_active((controller_label_placement)p, controller_label_variants[ci][interaction_mode][p][paste_mode_controller_label_variant_index]);
					}
					else {
						controller_labels[ci].set_active((controller_label_placement)p, controller_label_variants[ci][interaction_mode][p][point_selection_shape]);
					}
					break;*/
				}
				else if (p == CLP_TRACKPAD_RIGHT && ci == 1) {
					if (point_editing_tool == PT_SELECTION) {
						controller_labels[ci].set_active((controller_label_placement)p, box_is_constraint_label_variant);
						if (box_shaped_selection_is_constraint) {
							controller_labels[ci].set_label_color((controller_label_placement)p, box_is_constraint_label_variant, rgba(0.23, 0.67, 0.0, 0.0));
						}
						else {
							controller_labels[ci].set_label_color((controller_label_placement)p, box_is_constraint_label_variant, controller_label_color);
						}
						break;
					}
					{
						default_settings(ci, p);
					}
				}
				else if (p == CLP_TRACKPAD_LEFT && ci == 1) {
					if (point_editing_tool == PT_SELECTION) {
						controller_labels[ci].set_active((controller_label_placement)p, clear_box_label_variant);
						break;
					}
				}
				else if (p == CLP_MENU_BUTTON && ci == 1) {
					if (point_editing_tool == PT_SELECTION) {
						controller_labels[ci].set_active((controller_label_placement)p, box_is_active_labeling_variant);
						break;
					}
				}
				//fall through
				default_settings(ci, p);
				break;
			}
			case InteractionMode::CONFIG: {
				if (p == CLP_MENU_BUTTON && ci == 1) {
					if (spacing_tool_enabled) {
						controller_labels[ci].set_active((controller_label_placement)p, apply_spacing_label_variant);
						break;
					}
				}
				default_settings(ci, p);
				break;
			}
			default:
				default_settings(ci, p);
				break;
			}
		}
	}
}

void pointcloud_labeling_tool::update_palette()
{
	//update color map
	palette.set_colors(PALETTE_COLOR_MAPPING);

	if (color_map_buffer) {
		glNamedBufferData(color_map_buffer, (PALETTE_COLOR_MAPPING.size() - 1) * sizeof(vec4), PALETTE_COLOR_MAPPING.data() + 1, GL_STATIC_READ);
		color_map_buffer_size = (GLuint)(PALETTE_COLOR_MAPPING.size() - 1);
	}
}

vec3 pointcloud_labeling_tool::shape_offset(float radius) const
{
	return curr_offset_rhand + cgv::math::normalize(curr_offset_rhand) * radius;
}

void pointcloud_labeling_tool::show_clipboard_in_palette(pct::point_cloud_clipboard& pcc)
{
	
}


void pointcloud_labeling_tool::set_palette_label_text_map(const std::unordered_map<unsigned int, std::string>& map)
{
	static constexpr int labels_begin = 1; //points to "clear label"
	for (auto& label_name_pair : map) {
		palette.set_label_text(label_name_pair.first + labels_begin, label_name_pair.second);
	}
}

void pointcloud_labeling_tool::colorize_with_height() {
	
	auto& chunked_points = point_server_ptr->ref_chunks();

	chunked_points.download_buffers();

	vec3 pmin(std::numeric_limits<float>::infinity()), pmax(-std::numeric_limits<float>::infinity());
	for (auto& location_chunk_pair :  chunked_points) {
		auto& ch = *location_chunk_pair.second;
		for (unsigned int i = 0; i < ch.size(); ++i) {
			auto& pnt = ch.point_at(i).position();

			pmin.x() = std::min(pnt.x(), pmin.x());
			pmin.y() = std::min(pnt.y(), pmin.y());
			pmin.z() = std::min(pnt.z(), pmin.z());

			pmax.x() = std::max(pnt.x(), pmax.x());
			pmax.y() = std::max(pnt.y(), pmax.y());
			pmax.z() = std::max(pnt.z(), pmax.z());
		}
	}
	
	vec3 ext = (pmax - pmin);
	int minimal_ext_idx = 0;
	//if (ext.x() < ext.y() && ext.x() < ext.z())
	//	minimal_ext_idx = 0;
	if (ext.y() < ext.x() && ext.y() < ext.z())
		minimal_ext_idx = 1;
	if (ext.z() < ext.y() && ext.z() < ext.x())
		minimal_ext_idx = 2;

	for (auto& location_chunk_pair : chunked_points) {
		auto& ch = *location_chunk_pair.second;
		for (unsigned int i = 0; i < ch.size(); ++i) {
			auto& pnt = ch.point_at(i);
			float factor;
			switch (minimal_ext_idx) {
			case 0:
				factor = (pnt.position().x() - pmin.x()) / ext.x();
				break;
			case 1:
				factor = (pnt.position().y() - pmin.y()) / ext.y();
				break;
			case 2:
				factor = (pnt.position().z() - pmin.z()) / ext.z();
				break;
			}
			pnt.color() = rgb8((int)255 * factor, 0, (int)255 * (1 - factor));
		}
	}
	//push data to buffers
	chunked_points.upload_to_buffers();
}
///
void pointcloud_labeling_tool::print_point_cloud_info() {
	auto& chunked_points = point_server_ptr->ref_chunks();

	std::cout << "point loaded: " << source_point_cloud.get_nr_points() << std::endl;
	std::cout << "chunks used: " << chunked_points.num_chunks() << std::endl;
}
/// fills chunked_points with data generated from the source point cloud (source_pc)
void pointcloud_labeling_tool::prepare_point_cloud() noexcept
{ 
	point_server_ptr->use_point_cloud(source_point_cloud, preparation_settings);
	//make a lod to color lookup table
	auto col_lut = point_server_ptr->make_lod_to_color_lut();
	glNamedBufferData(lod_to_color_lut_buffer, sizeof(rgba) * col_lut.size(), col_lut.data(), GL_STATIC_READ);
	//get references to some point attributes
	auto& chunked_points = point_server_ptr->ref_chunks();
	label_attribute_id = chunked_points.find_attribute_id_by_name("label");
	normal_attribute_id = chunked_points.find_attribute_id_by_name("normal");
	// pivot of the two handed scaling
	cloud_center_model = vec3(0.f);
	if (source_point_cloud.get_nr_points() > 0) {
		vec3 lo(std::numeric_limits<float>::infinity()), hi(-std::numeric_limits<float>::infinity());
		for (size_t i = 0; i < source_point_cloud.get_nr_points(); ++i) {
			const vec3& p = source_point_cloud.pnt(i);
			for (int c = 0; c < 3; ++c) {
				lo[c] = std::min(lo[c], p[c]);
				hi[c] = std::max(hi[c], p[c]);
			}
		}
		cloud_center_model = 0.5f * (lo + hi);
	}
	// Build KNN tree for LABELING_3 control-point annotation
	build_knn_graph_async();
}

void pointcloud_labeling_tool::build_knn_graph_async() {
	// Wait for any previous background build to finish before starting a new one
	if (cp_build_future.valid())
		cp_build_future.wait();

	cp_knn_ready.store(false);
	cp_control_points.clear();
	cp_session_active = false;
	cp_clear_rays();
	cp_preview_dirty = false;
	cp_undo_buffer.clear();
	// invalidate everything derived from the previous point cloud
	cp_knn_idx.clear();
	cp_knn_idx.shrink_to_fit();
	cp_knn_graph_points = 0;
	cp_dist.clear();
	cp_label_result.clear();
	cp_visit_stamp.clear();
	cp_settled_stamp.clear();
	cp_touched.clear();
	cp_current_stamp = 0;

	if (source_point_cloud.get_nr_points() == 0)
		return;

	// Launch asynchronous build – source_point_cloud must not be modified until cp_knn_ready
	cp_build_future = std::async(std::launch::async, [this]() {
		size_t N = source_point_cloud.get_nr_points();
		if (N == 0) return;
		try {
			std::lock_guard<std::mutex> ann_lock(cp_ann_mutex);
			cp_ann_tree.build(source_point_cloud);

			// Compute average nearest-neighbor distance for cost normalization
			double sum_dist = 0.0;
			int sample_count = 0;
			int step = std::max((int)(N / 1000), 1); // sample ~1000 points
			std::vector<point_cloud_types::Idx> nn;
			for (size_t i = 0; i < N; i += step) {
				nn.clear();
				cp_ann_tree.extract_neighbors((point_cloud_types::Idx)i, 1, nn);
				if (!nn.empty() && nn[0] >= 0 && (size_t)nn[0] < N) {
					float d = length(source_point_cloud.pnt((point_cloud_types::Idx)i) - source_point_cloud.pnt(nn[0]));
					sum_dist += d;
					++sample_count;
				}
			}
			cp_avg_spacing = (sample_count > 0) ? (float)(sum_dist / sample_count) : 1.0f;
			if (!(cp_avg_spacing > 0.f) || !std::isfinite(cp_avg_spacing))
				cp_avg_spacing = 1.0f;

			// Precompute the KNN graph once. Querying the kd-tree inside the Dijkstra inner loop
			// was by far the dominant cost of every preview update and made ANN (which keeps
			// global state) reachable from several threads.
			const size_t graph_bytes = N * (size_t)CP_K * sizeof(int32_t);
			if (graph_bytes <= cp_knn_graph_budget_bytes) {
				std::vector<int32_t> graph;
				graph.assign(N * (size_t)CP_K, -1);
				std::vector<point_cloud_types::Idx> neighbors;
				for (size_t i = 0; i < N; ++i) {
					neighbors.clear();
					cp_ann_tree.extract_neighbors((point_cloud_types::Idx)i, CP_K, neighbors);
					const size_t n = std::min((size_t)CP_K, neighbors.size());
					for (size_t j = 0; j < n; ++j) {
						point_cloud_types::Idx v = neighbors[j];
						graph[i * (size_t)CP_K + j] = (v >= 0 && (size_t)v < N) ? (int32_t)v : -1;
					}
				}
				cp_knn_idx = std::move(graph);
				cp_knn_graph_points = N;
				std::cout << "[CP] KNN graph precomputed (" << (graph_bytes >> 20) << " MiB).\n";
			}
			else {
				std::cout << "[CP] KNN graph too large (" << (graph_bytes >> 20)
					<< " MiB), falling back to on demand kd-tree queries.\n";
			}

			cp_knn_ready.store(true);
			std::cout << "[CP] KNN tree built for " << N << " points (avg spacing=" << cp_avg_spacing << ").\n";
		}
		catch (const std::exception& e) {
			std::cerr << "[CP] build_knn_graph failed: " << e.what() << "\n";
		}
	});
}

void pointcloud_labeling_tool::cp_request_preview_update() {
	cp_preview_dirty = true;
}

void pointcloud_labeling_tool::cp_sync_session_label() {
	if ((InteractionMode)interaction_mode != InteractionMode::LABELING_3)
		return;
	if (!cp_session_active || cp_control_points.empty())
		return;
	bool changed = false;
	for (auto& cp : cp_control_points) {
		if (cp.label != picked_label) {
			cp.label = picked_label;
			changed = true;
		}
	}
	if (changed)
		cp_request_preview_update();
}

void pointcloud_labeling_tool::cp_restore_labels(std::vector<std::pair<uint32_t, GLint>>& undo_entries) {
	if (undo_entries.empty())
		return;
	if (!point_server_ptr || label_attribute_id < 0) {
		undo_entries.clear();
		return;
	}
	auto& point_labels = point_server_ptr->ref_chunks().get_attribute(label_attribute_id);
	GLint* labels = point_labels.data<GLint>();
	const size_t label_count = point_labels.size();
	if (!labels || label_count == 0) {
		undo_entries.clear();
		return;
	}
	size_t dirty_lo = label_count;
	size_t dirty_hi = 0;
	for (const auto& p : undo_entries) {
		if (p.first >= label_count)
			continue;
		labels[p.first] = p.second;
		if (p.first < dirty_lo) dirty_lo = p.first;
		if (p.first > dirty_hi) dirty_hi = p.first;
	}
	if (dirty_lo <= dirty_hi)
		point_labels.upload_range(dirty_lo, dirty_hi - dirty_lo + 1);
	undo_entries.clear();
}

/// Multi source Dijkstra over the KNN graph starting from every control point.
/// Writes labels into cp_label_result and collects reached point ids in cp_touched.
size_t pointcloud_labeling_tool::cp_propagate_labels() {
	cp_touched.clear();

	const size_t N = source_point_cloud.get_nr_points();
	if (N == 0 || cp_control_points.empty() || !cp_knn_ready.load())
		return 0;

	// (re)allocate scratch buffers only when the cloud size changed
	if (cp_dist.size() != N) {
		cp_dist.assign(N, std::numeric_limits<float>::infinity());
		cp_label_result.assign(N, -1);
		cp_visit_stamp.assign(N, 0);
		cp_settled_stamp.assign(N, 0);
		cp_current_stamp = 0;
	}
	// a new generation invalidates all entries of cp_dist/cp_label_result without touching them
	if (++cp_current_stamp == 0) {
		std::fill(cp_visit_stamp.begin(), cp_visit_stamp.end(), 0);
		std::fill(cp_settled_stamp.begin(), cp_settled_stamp.end(), 0);
		cp_current_stamp = 1;
	}
	const uint32_t stamp = cp_current_stamp;

	auto dist_of = [&](size_t i) -> float {
		return cp_visit_stamp[i] == stamp ? cp_dist[i] : std::numeric_limits<float>::infinity();
	};

	const bool has_graph = (cp_knn_graph_points == N) && (cp_knn_idx.size() == N * (size_t)CP_K);
	const bool has_normals = (normal_attribute_id >= 0);
	const vec3* normals = nullptr;
	size_t normals_count = 0;
	if (has_normals) {
		auto& normal_attribute = point_server_ptr->ref_chunks().get_attribute(normal_attribute_id);
		normals = normal_attribute.data<vec3>();
		normals_count = normal_attribute.size();
	}
	const bool has_colors = source_point_cloud.has_colors();
	// scale the geometric term by the average point spacing so Omega is resolution independent
	const float inv_spacing = (std::isfinite(cp_avg_spacing) && cp_avg_spacing > 0.f) ? (1.f / cp_avg_spacing) : 1.f;

	using Entry = std::tuple<float, uint32_t, GLint>;
	std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> pq;

	for (const auto& cp : cp_control_points) {
		const uint32_t cp_idx = cp.point_index;
		if (cp_idx >= N)
			continue;
		if (cp_visit_stamp[cp_idx] != stamp || cp_dist[cp_idx] > 0.f) {
			cp_visit_stamp[cp_idx] = stamp;
			cp_dist[cp_idx] = 0.f;
			cp_label_result[cp_idx] = cp.label;
			cp_touched.push_back(cp_idx);
			pq.push(Entry(0.f, cp_idx, cp.label));
		}
	}

	std::vector<point_cloud_types::Idx> neighbors;
	size_t expanded = 0;
	size_t skipped_invalid = 0;
	while (!pq.empty()) {
		const Entry top = pq.top(); pq.pop();
		const float cost = std::get<0>(top);
		const uint32_t u = std::get<1>(top);
		const GLint lbl = std::get<2>(top);
		if (u >= N || cost > dist_of(u)) continue; // stale entry
		// Dijkstra never has to expand a node twice. Enforcing that explicitly bounds the loop
		// by the number of points even if some edge weight is degenerate (a single NaN weight
		// makes every ordering comparison false and would otherwise cycle the queue forever).
		if (cp_settled_stamp[u] == stamp) continue;
		cp_settled_stamp[u] = stamp;
		if (cost > cp_Omega_max) break;            // exceeded max propagation cost
		if (++expanded > cp_max_visited_points) {
			std::cerr << "[CP] propagation stopped at " << cp_max_visited_points
				<< " points, lower Omega to cover a larger area.\n";
			break;
		}

		const int32_t* nb_begin = nullptr;
		size_t nb_count = 0;
		if (has_graph) {
			nb_begin = cp_knn_idx.data() + (size_t)u * (size_t)CP_K;
			nb_count = CP_K;
		}
		else {
			neighbors.clear();
			{
				std::lock_guard<std::mutex> ann_lock(cp_ann_mutex);
				cp_ann_tree.extract_neighbors((point_cloud_types::Idx)u, CP_K, neighbors);
			}
			nb_count = neighbors.size();
		}

		const vec3& pu = source_point_cloud.pnt(u);
		for (size_t j = 0; j < nb_count; ++j) {
			const int32_t v = has_graph ? nb_begin[j] : (int32_t)neighbors[j];
			if (v < 0 || (size_t)v >= N) continue;
			if (cp_settled_stamp[v] == stamp) continue;

			// Position-based edge cost (normalized by average spacing)
			const vec3& pv = source_point_cloud.pnt(v);
			float w = cp_alpha_p * (length(pv - pu) * inv_spacing);

			// Normal similarity cost (1 - |cos(angle)|)
			if (normals && (size_t)u < normals_count && (size_t)v < normals_count) {
				const vec3& nu = normals[u];
				const vec3& nv = normals[v];
				const float len_u = length(nu), len_v = length(nv);
				if (len_u > 1e-6f && len_v > 1e-6f) {
					const float cos_a = std::abs(dot(nu / len_u, nv / len_v));
					w += cp_alpha_n * (1.f - cos_a);
				}
			}

			// Color similarity cost
			if (has_colors) {
				const auto cu = source_point_cloud.clr(u);
				const auto cv = source_point_cloud.clr(v);
				const float dr = cu.R() - cv.R();
				const float dg = cu.G() - cv.G();
				const float db = cu.B() - cv.B();
				w += cp_alpha_c * std::sqrt(dr * dr + dg * dg + db * db);
			}

			const float new_dist = cost + w;
			// Points with invalid coordinates/colors (NaN is common in raw scans) would produce a
			// NaN weight. Every comparison against NaN is false, so such an edge would bypass both
			// the Omega cutoff and the relaxation test and keep re-entering the queue.
			if (!std::isfinite(new_dist) || new_dist < 0.f) {
				++skipped_invalid;
				continue;
			}
			if (new_dist > cp_Omega_max || new_dist >= dist_of(v))
				continue;
			if (cp_visit_stamp[v] != stamp) {
				cp_visit_stamp[v] = stamp;
				cp_touched.push_back((uint32_t)v);
			}
			cp_dist[v] = new_dist;
			cp_label_result[v] = lbl;
			pq.push(Entry(new_dist, (uint32_t)v, lbl));
		}
	}
	if (skipped_invalid > 0)
		std::cout << "[CP] skipped " << skipped_invalid
			<< " edges with a non finite cost (invalid point coordinates or colors).\n";
	return cp_touched.size();
}

void pointcloud_labeling_tool::cp_apply_labels() {
	if (!cp_knn_ready.load() || cp_control_points.empty()) {
		std::cout << "[CP] Nothing to apply (no CPs or KNN not ready).\n";
		return;
	}
	cp_update_preview();
	std::cout << "[CP] Labels applied to " << cp_undo_buffer.size() << " points from "
		<< cp_control_points.size() << " control points (limit=" << cp_Omega_max
		<< ", avg_spacing=" << cp_avg_spacing << ").\n";
}

/// Rebuilds the cp_omega_label text showing all 4 CP parameters.
/// The currently selected param (cp_selected_param) is prefixed with ">>".
void pointcloud_labeling_tool::update_cp_params_label() {
	if (cp_omega_label_id == (uint32_t)-1) return;
	static const char* names[4] = { "Omega", "alpha_p", "alpha_n", "alpha_c" };
	std::string text;
	for (int i = 0; i < 4; ++i) {
		text += (i == cp_selected_param ? ">>" : "  ");
		text += names[i];
		text += ": ";
		if (i == 0) {
			text += std::to_string((int)cp_Omega_max);
		} else {
			float val = (i == 1) ? cp_alpha_p : (i == 2) ? cp_alpha_n : cp_alpha_c;
			char buf[16];
			std::snprintf(buf, sizeof(buf), "%.2f", val);
			text += buf;
		}
		if (i < 3) text += "\n";
	}
	text_labels.update_label_text(cp_omega_label_id, text);
	text_labels.place_label(cp_omega_label_id,
		vec3(-0.06f, 0.0f, -0.06f), tool_label_ori, CS_LEFT_CONTROLLER, LA_RIGHT, tool_label_scale);
	// Also update the palette param-toggle button (pos 12) if it exists
	{
		int id = palette.get_shortcut_id(12);
		if (palette.object_id_is_valid(id)) {
			char buf[48];
			if (cp_selected_param == 0)
				std::snprintf(buf, sizeof(buf), "%d/4\n%s:\n%d", cp_selected_param + 1, names[cp_selected_param], (int)cp_Omega_max);
			else {
				float val = (cp_selected_param == 1) ? cp_alpha_p : (cp_selected_param == 2) ? cp_alpha_n : cp_alpha_c;
				std::snprintf(buf, sizeof(buf), "%d/4\n%s:\n%.2f", cp_selected_param + 1, names[cp_selected_param], val);
			}
			palette.set_label_text(id, buf);
			palette.set_palette_changed();
		}
	}
	refresh_dynamic_button_icons();
}

void pointcloud_labeling_tool::cp_update_preview() {
	cp_preview_dirty = false;
	cp_last_preview_time = std::chrono::steady_clock::now();

	if (!cp_knn_ready.load() || !point_server_ptr)
		return;

	auto& chunked_points = point_server_ptr->ref_chunks();
	if (label_attribute_id < 0)
		return;
	auto& point_labels = chunked_points.get_attribute(label_attribute_id);
	GLint* labels = point_labels.data<GLint>();
	// Never index beyond the allocated label buffer: the point cloud and the chunked
	// attribute can get out of sync (paste/fuse/rechunk) and an overflow here silently
	// corrupts the heap and crashes later.
	const size_t label_count = point_labels.size();
	if (!labels || label_count == 0)
		return;

	// If this is the very first CP of a fresh session (undo buffer empty), sync GPU->CPU
	// so that labels applied by painter/sculpt are not lost when we read the CPU buffer.
	if (cp_undo_buffer.empty())
		point_labels.download();

	// track the range of modified elements so only that part has to be sent to the gpu again
	size_t dirty_lo = label_count;
	size_t dirty_hi = 0;
	auto mark_dirty = [&](size_t i) {
		if (i < dirty_lo) dirty_lo = i;
		if (i > dirty_hi) dirty_hi = i;
	};

	// Restore any previously previewed points to their original labels before re-running
	for (const auto& p : cp_undo_buffer) {
		if (p.first < label_count) {
			labels[p.first] = p.second;
			mark_dirty(p.first);
		}
	}
	cp_undo_buffer.clear();

	// the point under a held ray takes part in the preview as a tentative control point
	const bool has_hover = cp_any_ray_active() && cp_hover_index >= 0 && (size_t)cp_hover_index < source_point_cloud.get_nr_points();
	if (cp_control_points.empty() && !has_hover) {
		if (dirty_lo <= dirty_hi)
			point_labels.upload_range(dirty_lo, dirty_hi - dirty_lo + 1);
		return;
	}

	if (has_hover)
		cp_control_points.push_back(ControlPoint{ (uint32_t)cp_hover_index, picked_label });
	cp_propagate_labels();
	if (has_hover)
		cp_control_points.pop_back();

	// Write preview labels to GPU buffer, saving old values for undo/cancel
	cp_undo_buffer.reserve(cp_touched.size());
	for (const uint32_t i : cp_touched) {
		if (i >= label_count || cp_label_result[i] < 0)
			continue;
		// overpaint protection: keep points that already carry a semantic label
		if (protect_labeled_points && (labels[i] >> 16) != 0 && (cp_label_result[i] >> 16) != 0)
			continue;
		cp_undo_buffer.push_back(std::make_pair(i, labels[i]));
		labels[i] = cp_label_result[i];
		mark_dirty(i);
	}
	if (dirty_lo <= dirty_hi)
		point_labels.upload_range(dirty_lo, dirty_hi - dirty_lo + 1);

	std::cout << "[CP] Preview: " << cp_undo_buffer.size() << " points from " << cp_control_points.size() << " CPs.\n";
}

///
void pointcloud_labeling_tool::on_point_cloud_fit_table()
{
	if (source_point_cloud.get_nr_points() == 0)
		return;
	auto& chunked_points = point_server_ptr->ref_chunks();

	chunked_points.download_buffers();
	
	vec3 pmin(std::numeric_limits<float>::infinity()), pmax(-std::numeric_limits<float>::infinity());
	double centroid_sum[3] = { 0.0, 0.0, 0.0 };
	dmat4 model_transform = point_server_ptr->get_point_cloud_model_transform();
	float scale = 1.f;

	//todo may use points stored in point_cloud_server for centroid computation, source_pc may be out of sync
	for (int i = 0; i < source_point_cloud.get_nr_points(); ++i) {
		vec3 pnt = model_transform * dvec4(source_point_cloud.pnt(i).lift());
		centroid_sum[0] += pnt.x();
		centroid_sum[1] += pnt.y();
		centroid_sum[2] += pnt.z();
		pmin.x() = std::min(pnt.x(), pmin.x());
		pmin.y() = std::min(pnt.y(), pmin.y());
		pmin.z() = std::min(pnt.z(), pmin.z());
		pmax.x() = std::max(pnt.x(), pmax.x());
		pmax.y() = std::max(pnt.y(), pmax.y());
		pmax.z() = std::max(pnt.z(), pmax.z());
	}
	// summed in double: a float sum over millions of points drifts away from the real centre
	const double inv_count = 1.0 / (double)source_point_cloud.get_nr_points();
	vec3 centroid((float)(centroid_sum[0] * inv_count), (float)(centroid_sum[1] * inv_count), (float)(centroid_sum[2] * inv_count));
	vec3 ext = (pmax - pmin);

	scale = (1.0 / static_cast<double>(*std::max_element(ext.begin(), ext.end())));

	//source_pc.ref_point_cloud_scale() *= scale;
	rescale_point_cloud(point_server_ptr->ref_point_cloud_scale() * scale);

	mat4 new_model_transform = cgv::math::translate4(point_server_ptr->ref_point_cloud_position())
		* cgv::math::rotate4<float>(point_server_ptr->ref_point_cloud_rotation())
		* cgv::math::scale4(point_server_ptr->ref_point_cloud_scale(), point_server_ptr->ref_point_cloud_scale(), point_server_ptr->ref_point_cloud_scale());

	vec3 p_bottom(centroid.x(), pmin.y(), centroid.z());
	p_bottom = new_model_transform * mat4(cgv::math::inv(model_transform)) * p_bottom.lift();
	
	vec3 move(0);

	move.y() = table_height;
	move -= p_bottom;
	point_server_ptr->ref_point_cloud_position() += move;
}

void pointcloud_labeling_tool::on_add_point_cloud_to_clipboard()
{
	std::string fn = cgv::gui::file_open_dialog("source point cloud(*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las)", "Point cloud files:*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;");
	if (fn.empty())
		return;

	std::unique_ptr<point_cloud_record> pcr_ptr = std::make_unique<point_cloud_record>();
	pcr_ptr->points = std::make_unique<point_cloud>();
	//read new pointcloud	
	pcr_ptr->points->read(fn);
	if (file_contains_label_groups && pcr_ptr->points->has_labels()) {
		size_t num_points = pcr_ptr->points->get_nr_points();
		for (size_t i = 0; i < num_points; ++i) {
			pcr_ptr->points->label(i) = (pcr_ptr->points->label(i) >> 16);
		}
	}

	pcr_ptr->compute_centroid();
	pcr_ptr->name = cgv::utils::file::get_file_name(fn);

	clipboard_ptr->move_from(pcr_ptr);
	post_redraw();
}

void pointcloud_labeling_tool::on_load_point_cloud_cb()
{
	std::string fn = cgv::gui::file_open_dialog("source point cloud(*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd)", "Point cloud files:*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd;");
	if (fn.empty())
		return;

	//clear parameters 
	on_clear_point_cloud_cb();
	//read new pointcloud	
	source_point_cloud.read(fn);
	std::cout << "source_pc.read done." << std::endl;
	//this is for loading the old color format
	if (file_contains_label_groups && source_point_cloud.has_labels()) {
		size_t num_points = source_point_cloud.get_nr_points();
		for (size_t i = 0; i < num_points; ++i) {
			source_point_cloud.label(i) = (source_point_cloud.label(i) >> 16);
		}
	}
	// the first mode is Teleport
	update_interaction_mode((InteractionMode)interaction_mode);

	//the octree_lod_generator expects the input points to be an array of structs, so we need to reshape the data
	//prepare_point_cloud() does this, the labels from source_pc will end up in a point_labels attribute and the points in chunked_points
	prepare_point_cloud();
	std::cout << "prepare_point_cloud done." << std::endl;

	if (pointcloud_fit_table) {
		on_point_cloud_fit_table();
		std::cout << "automatic_scale_to_fit_table done." << std::endl;	
	}
	source_name = cgv::utils::file::get_file_name(fn);
	post_redraw();

	std::cout << "loaded pointcloud " << fn << " with " << source_point_cloud.get_nr_points() << " points!\n";
}

void pointcloud_labeling_tool::on_load_comparison_point_cloud_1_cb()
{
	std::string fn = cgv::gui::file_open_dialog("source point cloud(*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd)", "Point cloud files:*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd;");
	if (fn.empty())
		return;

	//read new pointcloud	
	pc_1.read(fn);
	std::cout << "source_pc.read done." << std::endl;
	if (file_contains_label_groups && pc_1.has_labels()) {
		size_t num_points = pc_1.get_nr_points();
		for (size_t i = 0; i < num_points; ++i) {
			pc_1.label(i) = (pc_1.label(i) >> 16);
		}
	}

	std::cout << "loaded pointcloud " << fn << " with " << pc_1.get_nr_points() << " points!\n";
}

void pointcloud_labeling_tool::on_load_comparison_point_cloud_2_cb()
{
	std::string fn = cgv::gui::file_open_dialog("source point cloud(*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd)", "Point cloud files:*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd;");
	if (fn.empty())
		return;

	//read new pointcloud	
	pc_2.read(fn);
	std::cout << "source_pc.read done." << std::endl;
	if (file_contains_label_groups && pc_2.has_labels()) {
		size_t num_points = pc_2.get_nr_points();
		for (size_t i = 0; i < num_points; ++i) {
			pc_2.label(i) = (pc_2.label(i) >> 16);
		}
	}

	std::cout << "loaded pointcloud " << fn << " with " << pc_2.get_nr_points() << " points!\n";
}

void pointcloud_labeling_tool::on_load_annotated_point_cloud_cb()
{
	std::string fn = cgv::gui::file_open_dialog("source point cloud(*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd)", "Point cloud files:*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd;");
	if (fn.empty())
		return;

	//read new pointcloud	
	pc_annotated.read(fn);
	std::cout << "source_pc.read done." << std::endl;
	if (file_contains_label_groups && pc_annotated.has_labels()) {
		size_t num_points = pc_annotated.get_nr_points();
		for (size_t i = 0; i < num_points; ++i) {
			pc_annotated.label(i) = (pc_annotated.label(i) >> 16);
		}
	}

	std::cout << "loaded pointcloud " << fn << " with " << pc_annotated.get_nr_points() << " points!\n";
}

void pointcloud_labeling_tool::on_compare_annotated_data()
{
	for (int i = 0; i < source_point_cloud.get_nr_points(); ++i)
	{
		for (int j = 0; j < pc_annotated.get_nr_points(); ++j)
		{
			if (source_point_cloud.pnt(i) == pc_annotated.pnt(j))
			{

			}
		}
	}
}

void pointcloud_labeling_tool::on_load_comparison_point_cloud_cb()
{
	size_t num_points = pc_2.get_nr_points();
	if (pc_1.get_nr_points() != num_points || num_points == 0) {
		std::cout << "Error: Point clouds do not match in size or are empty.\n";
		return;
	}

	// Maps to store label counts
	std::unordered_map<int, int> intersection, union_pc1, union_pc2;

	for (size_t i = 0; i < num_points; ++i) {
		int label1 = pc_1.label(i);
		int label2 = pc_2.label(i);

		if (label1 == label2) {
			intersection[label1]++;
		}

		union_pc1[label1]++;
		union_pc2[label2]++;
	}

	// Calculate IoU for each label and overall IoU
	std::unordered_map<int, float> iou_per_label;
	int total_intersection = 0, total_union = 0;

	// Calculate IoU for each label
	for (const auto& p : union_pc1) {
		int label = p.first;
		int union_count = p.second + union_pc2[label] - intersection[label];
		int intersect_count = intersection[label];

		iou_per_label[label] = static_cast<float>(intersect_count) / union_count;

		// Accumulate totals for overall IoU
		total_intersection += intersect_count;
		total_union += union_count;
	}

	// Include labels that only appear in pc_2
	for (const auto& p : union_pc2) {
		if (union_pc1.find(p.first) == union_pc1.end()) {
			total_union += p.second;
		}
	}

	// Calculate overall IoU
	float overall_iou = static_cast<float>(total_intersection) / total_union;

	// Output IoU for each label
	for (const auto& p : iou_per_label) {
		std::cout << "Label " << p.first << " IoU: " << p.second * 100.0f << "%\n";
	}

	// Output overall IoU
	std::cout << "Overall IoU: " << overall_iou * 100.0f << "%\n";
}

void pointcloud_labeling_tool::on_clear_comparison_point_cloud_cb()
{
	pc_1.clear();
	pc_2.clear();
	history_ptr->remove_all();
	label_attribute_id = -1;
	normal_attribute_id = -1;
	prepare_point_cloud();
	overview_mode = false;
	post_redraw();
}

void pointcloud_labeling_tool::on_load_ori_pc_cb()
{
	std::string fn = cgv::gui::file_open_dialog("source point cloud(*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd)", "Point cloud files:*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd;");
	if (fn.empty())
		return;

	//read new pointcloud	
	pc_gt.read(fn);
	std::cout << "source_pc.read done." << std::endl;
	if (file_contains_label_groups && pc_gt.has_labels()) {
		size_t num_points = pc_gt.get_nr_points();
		for (size_t i = 0; i < num_points; ++i) {
			pc_gt.label(i) = (pc_gt.label(i) >> 16);
		}
	}

	std::cout << "loaded pointcloud " << fn << " with " << pc_gt.get_nr_points() << " points!\n";
}

void pointcloud_labeling_tool::on_load_anno_pcs_cb() 
{
	std::string directory_str = cgv::gui::directory_open_dialog("source point cloud(*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd)", "Point cloud files:*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd;");
	std::vector<string> filelists;
	getfilelist(directory_str, filelists);
	point_cloud temp;
	for (int i = 0; i < filelists.size(); ++i)
	{
		temp.clear();
		std::cout << filelists.at(i) << std::endl;
		std::string filename = directory_str + "/" + filelists.at(i) + ".txt";
		temp.read(filename);
		pc_list.push_back(temp);
		std::cout << "number: " << pc_list.at(i).get_nr_points() << std::endl;
	}
	/*std::unordered_map<std::string, point_cloud> annotatedClouds;

	for (const auto& filename : filenames) {
		annotatedClouds[filename] = loadPointCloud(filename);
	}

	return annotatedClouds;*/
}

void pointcloud_labeling_tool::getdirectorylist(const std::string& dirpath, std::vector<std::string>& directorylist)
{
	std::string path = dirpath + "/*.*";
	_finddata_t file;
	long handle;
	if ((handle = _findfirst(path.c_str(), &file)) == -1) {
		std::cout << "Not Found File!" << std::endl;
	}
	else {
		_findnext(handle, &file); //.

		while (_findnext(handle, &file) == 0) {
			std::string directoryname = file.name;
			directorylist.push_back(directoryname);
		}
	}
	_findclose(handle);
}

void pointcloud_labeling_tool::getfilelist(const std::string& dirpath, std::vector<std::string>& filelist)
{
	std::string path = dirpath + "/*.*";
	_finddata_t file;
	intptr_t handle;
	if ((handle = _findfirst(path.c_str(), &file)) == -1) {
		std::cout << "Not Found File!" << std::endl;
	}
	else {
		_findnext(handle, &file); //.

		while (_findnext(handle, &file) == 0) {
			std::string filename = file.name;
			if (filename.size() > 4 && filename.substr(filename.length() - 4, 4) == ".txt") {
				filelist.push_back(filename.substr(0, filename.length() - 4));
			}
		}
	}
	_findclose(handle);
}

void pointcloud_labeling_tool::on_load_CAD_cb() {
	std::string fn = cgv::gui::file_open_dialog("source point cloud(*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd)", "Point cloud files:*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd;");
	if (fn.empty())
		return;

	M.read(fn);

	std::cout << "loaded CAD " << fn << " with " << pc_2.get_nr_points() << " points!\n";
}

void pointcloud_labeling_tool::on_load_scannet_gt_cb() {
	std::string fn = cgv::gui::file_open_dialog("source point cloud(*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd)", "Point cloud files:*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd;");
	if (fn.empty())
		return;
}

void pointcloud_labeling_tool::draw_surface(cgv::render::context& ctx, bool opaque_part)
{
	if (have_new_mesh) {
		// auto-compute mesh normals if not available
		if (!M.has_normals())
			M.compute_vertex_normals();
		// [re-]compute mesh render info
		mesh_info.destruct(ctx);
		mesh_info.construct(ctx, M);
		// bind mesh attributes to standard surface shader program
		mesh_info.bind(ctx, ctx.ref_surface_shader_program(true), true);
		mesh_info.bind_wireframe(ctx, ref_cone_renderer(ctx).ref_prog(), true);
		// ensure that materials are presented in gui
		post_recreate_gui();
		have_new_mesh = false;
	}
	// remember current culling setting
	GLboolean is_culling = glIsEnabled(GL_CULL_FACE);
	GLint cull_face;
	glGetIntegerv(GL_CULL_FACE_MODE, &cull_face);

	// ensure that opengl culling is identical to shader program based culling
	if (cull_mode > 0) {
		glEnable(GL_CULL_FACE);
		glCullFace(cull_mode == CM_BACKFACE ? GL_BACK : GL_FRONT);
	}
	else
		glDisable(GL_CULL_FACE);

	// choose a shader program and configure it based on current settings
	shader_program& prog = ctx.ref_surface_shader_program(true);
	prog.set_uniform(ctx, "culling_mode", (int)cull_mode);
	prog.set_uniform(ctx, "map_color_to_material", (int)color_mapping);
	prog.set_uniform(ctx, "illumination_mode", (int)illumination_mode);
	// set default surface color for color mapping which only affects 
	// rendering if mesh does not have per vertex colors and color_mapping is on
	//prog.set_attribute(ctx, prog.get_color_index(), surface_color);
	ctx.set_color(surface_color);
	// render the mesh from the vertex buffers with selected program
	mesh_info.draw_all(ctx, false, false);

	// recover opengl culling mode
	if (is_culling)
		glEnable(GL_CULL_FACE);
	else
		glDisable(GL_CULL_FACE);
	glCullFace(cull_face);
}

void pointcloud_labeling_tool::draw_mesh() {
	have_new_mesh = true;
	show_surface = true;
	show_vertices = true;
	show_wireframe = true;
}

void pointcloud_labeling_tool::adapt_parameters(const int current_framerate) {
	float temp_ps = source_point_cloud.ref_render_style().pointSize;
	float temp_clod = source_point_cloud.ref_render_style().CLOD;
	if (current_framerate < desired_fps) {
		// If the current framerate is less than the desired framerate,
		// decrease the sizeMultiplier to render points smaller, which should be less intensive
		temp_ps *= (1.0f - adaptation_rate);
		// Optionally, adjust CLOD to decrease level of detail dynamically
		temp_clod += adaptation_rate;
	}
	else if (current_framerate > stable_fps) {
		// If performance allows, we can increase quality by decreasing targetSpacing
		// and increasing sizeMultiplier, but make sure not to exceed desired framerate
		temp_ps *= (1.0f + adaptation_rate);
		temp_clod -= adaptation_rate;
	}
	// Clamp sizeMultiplier and targetSpacing to prevent over-scaling
	source_point_cloud.ref_render_style().pointSize = cgv::math::clamp(temp_ps, 0.01f, 1.0f);
	source_point_cloud.ref_render_style().CLOD = cgv::math::clamp(temp_clod, 1.0f, 5.0f);
	update_member(&source_point_cloud.ref_render_style().pointSize);
	update_member(&source_point_cloud.ref_render_style().CLOD);
}

vec3 pointcloud_labeling_tool::bezier_point(double t, const vec3 p0, const vec3 p1, const vec3 p2, const vec3 p3)
{
	double u = 1 - t;
	double tt = t * t;
	double uu = u * u;
	double uuu = uu * u;
	double ttt = tt * t;

	vec3 point = p0 * uuu;    // First term
	point = point + p1 * (3 * uu * t); // Second term
	point = point + p2 * (3 * u * tt); // Third term
	point = point + p3 * ttt;    // Fourth term
	return point;
}

// Function to interpolate between two points
vec3 pointcloud_labeling_tool::interpolate(const vec3& p0, const vec3& p1, float t) {
	return {
		(1 - t) * p0.x() + t * p1.x(),
		(1 - t) * p0.y() + t * p1.y(),
		(1 - t) * p0.z() + t * p1.z()
	};
}

// Generate Bezier surface points
point_cloud pointcloud_labeling_tool::generateBezierSurface(const vec3& p0, const vec3& p1, const vec3& p2, const vec3& p3, int numPoints) {
	//std::vector<vec3> surfacePoints;
	point_cloud surfacePTS;
	for (int i = 0; i < numPoints; ++i) {
		float u = i / (float)(numPoints - 1);
		for (int j = 0; j < numPoints; ++j) {
			float v = j / (float)(numPoints - 1);

			// Interpolate the points
			vec3 p01 = interpolate(p0, p1, u);
			vec3 p32 = interpolate(p3, p2, u);
			point_cloud_types::Pnt p = interpolate(p01, p32, v);
			rgb c = rgb(1.0, 0.0, 0.0);
			surfacePTS.add_point(p, c);
		}
	}
	return surfacePTS;
}

void pointcloud_labeling_tool::load_labels_from(const std::string& fn) {
	std::fstream file = std::fstream(fn, std::fstream::in);
	if (!file.good()) {
		std::cerr << "can't open file " << fn << std::endl;
		return;
	}
	//load file name, and output label name and color
	std::unordered_map<unsigned int, std::string> names;
	std::unordered_map<unsigned int, cgv::media::color<float>> colors;
	parse_label_mappings(file, &names, &colors);
	set_palette_label_text_map(names);
	set_palette_label_color_map(colors);
}

void pointcloud_labeling_tool::on_load_palette_labels()
{
	std::string fn = cgv::gui::file_open_dialog("label mappings(*.palette;*.txt)", "*.palette;*.txt;");
	if (fn.empty())
		return;
	load_labels_from(fn);
}
///
void pointcloud_labeling_tool::on_load_s3d_labels_cb()
{
	std::string fn = cgv::gui::file_open_dialog("label mappings(*.labels)", "*.labels;");
	if (fn.empty())
		return;
	load_label_nr_from(fn);
}

void pointcloud_labeling_tool::on_store_s3d_labels_cb() {
	std::string fn = cgv::gui::file_save_dialog("label mappings(*.labels)", "*.labels;");
	if (fn.empty())
		return;
	store_label_nr_to(fn);
	std::cout << "wrote labels to " << fn << std::endl;
}

void pointcloud_labeling_tool::on_generate_large_pc_cb()
{
	point_cloud large_pc;
	large_pc.create_colors();
	//large_pc.resize(1000000);
	point_cloud::Pnt point;
	point_cloud::Clr color;
	for (int i = 0; i< 10000000; ++i)
	{
		point.x() = 256 * rand() / (RAND_MAX + 1.0f);
		point.y() = 256 * rand() / (RAND_MAX + 1.0f);
		point.z() = 256 * rand() / (RAND_MAX + 1.0f);
		color = point_cloud::Clr(256 * rand() / (RAND_MAX + 1.0f), 256 * rand() / (RAND_MAX + 1.0f), 256 * rand() / (RAND_MAX + 1.0f));
		large_pc.add_point(point);
		large_pc.clr(i) = color;
	}
	std::string fn = cgv::gui::file_save_dialog("point cloud(*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd)", "Point cloud files:*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd;");
	if (fn.empty())
		return;

	large_pc.write(fn);
}
///
void pointcloud_labeling_tool::parallel_saving() {
	std::string fn = cgv::gui::file_save_dialog("point cloud(*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd)", "Point cloud files:*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd;");
	if (fn.empty())
		return;
	source_point_cloud.write(fn);
	std::cout << "saved!" << std::endl;
}
///
void pointcloud_labeling_tool::on_save_point_cloud_cb()
{
	auto& chunked_points = point_server_ptr->ref_chunks();

	if (chunked_points.num_points() == 0) {
		std::cout << "save point cloud: nothing to save\n";
		return;
	}
	//copy label buffer from gpu memory to point_labels
	sync_data();
	//copy data from chunks to source_pc for the case anything was changed, also applies point deletions
	copy_chunks_to_point_cloud(source_point_cloud);
	if (writing_thread && writing_thread->joinable()) {
		writing_thread->join();
		delete writing_thread;
	}
	writing_thread = new std::thread(&pointcloud_labeling_tool::parallel_saving, this);
}
///
void pointcloud_labeling_tool::on_clear_point_cloud_cb()
{
	source_point_cloud.clear();
	history_ptr->remove_all();
	painter_session_active = false;
	label_attribute_id = -1;
	normal_attribute_id = -1;
	prepare_point_cloud();
	overview_mode = false;
	post_redraw();
}
///
void pointcloud_labeling_tool::on_point_cloud_style_cb()
{
	post_redraw();
}
///
void pointcloud_labeling_tool::on_lod_mode_change()
{
	
}
///
void pointcloud_labeling_tool::on_move_to_center() {
	dvec4 centroid = dvec4(0, 0, 0, 1);
	for (int i = 0; i < source_point_cloud.get_nr_points(); ++i) {
		const vec3& pnt = source_point_cloud.pnt(i);
		centroid += dvec4(pnt.x(), pnt.y(), pnt.z(), 0.0);
	}
	centroid = centroid / source_point_cloud.get_nr_points();

	source_point_cloud.ref_point_cloud_position() = vec3(-centroid.x(),-centroid.y(),-centroid.z());
}

void pointcloud_labeling_tool::on_toggle_show_labeled_points_only()
{
	if (visible_point_groups & 1) {
		visible_point_groups = ~(~0u << 32) & (~0u << 16);
	}
	else {
		visible_point_groups = (GLint)point_label_group::VISIBLE;
	}
	post_recreate_gui();
}

void pointcloud_labeling_tool::on_clear_all_labels()
{
	if (point_server_ptr)
		point_server_ptr->label_all_points(make_label(0, point_label_group::VISIBLE), (GLint)point_label_group::VISIBLE, 0);
}


void pointcloud_labeling_tool::fetch_from_rgbd(bool x) {
	if (x) {
		auto* point_cloud_provider = point_cloud_providers.size() > 0 ? point_cloud_providers[0] : nullptr;
		point_cloud_registration.set_provider(point_cloud_provider);
	}
	else {
		point_cloud_registration.set_provider(nullptr);
	}
}

void pointcloud_labeling_tool::on_rechunk() {
	auto& chunked_points = point_server_ptr->ref_chunks();

	if (chunks_disabled) {
		//rechunk reenables usage of chunks
		set("skip_frustum_culling", false);
		chunks_disabled = false;
		point_cloud_interaction_settings.use_chunks = true;
		update_member(&skip_frustum_culling);
	}
	if (preparation_settings.auto_chunk_cube_size) {
		preparation_settings.chunk_cube_size = point_server_ptr->compute_chunk_size(source_point_cloud, preparation_settings);
		update_member(&preparation_settings.chunk_cube_size);
	}

	point_server_ptr->rechunk_point_cloud(preparation_settings.chunk_cube_size);
}

void pointcloud_labeling_tool::on_make_infinite_chunk() {
	auto& chunked_points = point_server_ptr->ref_chunks();

	//effectivly disables chunks, thus disable optimizations that require chunks
	set("skip_frustum_culling", true);
	chunks_disabled = true;
	point_cloud_interaction_settings.use_chunks = false;
	chunked_points.download_buffers();
	chunked_points.disable_chunks();
}

void pointcloud_labeling_tool::load_label_names_from(const std::string& fn)
{
	std::fstream file = std::fstream(fn, std::fstream::in);
	if (!file.good()) {
		std::cerr << "can't open file " << fn << std::endl;
		return;
	}
	auto name_mapping = parse_label_mappings(file);
	set_palette_label_text_map(name_mapping);
}
///
void pointcloud_labeling_tool::load_label_nr_from(const std::string& fn)
{
	auto& chunked_points = point_server_ptr->ref_chunks();

	//synchronize point data
	sync_data();

	//open file
	std::fstream file = std::fstream(fn, std::fstream::in);
	if (!file.good()) {
		std::cerr << "can't open file " << fn << std::endl;
		return;
	}
	
	//read line by line
	std::string line;
	int i = 0;
	auto& point_labels = chunked_points.get_attribute(label_attribute_id);
	while (file.good() && i < source_point_cloud.get_nr_points()) {
		if (point_labels.size() <= i) {
			std::cerr << "The number of labels defined in the label file exceed the number of points in the point cloud! Any excess labels will be discarded\n";
			break;
		}
		getline(file, line);
		int l = std::stoi(line);
		//assign labels based on file content
		point_labels.data<GLint>()[i++] = make_label(l, point_label_group::VISIBLE);
	}
	if (point_labels.size() > 0) {
		point_labels.upload();
	}

	std::cout << "finish" << std::endl;
}

void pointcloud_labeling_tool::store_label_nr_to(const std::string& fn) {
	auto& chunked_points = point_server_ptr->ref_chunks();
	
	//synchronize point data
	sync_data();
	//open file
	std::fstream file = std::fstream(fn, std::fstream::out);
	if (!file.good()) {
		std::cerr << "can't open file " << fn << std::endl;
		return;
	}
	auto& point_labels = chunked_points.get_attribute(label_attribute_id);
	for (int i = 0; i < chunked_points.num_points();++i) {
		file << remove_label_group(point_labels.data<GLint>()[i]) << '\n';
	}
	file.close();
}


std::pair<std::vector<pointcloud_labeling_tool::LODPoint>, std::vector<GLuint>> pointcloud_labeling_tool::collect_points(cgv::render::context& ctx, int label_groups)
{
	std::pair<std::vector<pointcloud_labeling_tool::LODPoint>, std::vector<GLuint>> collected;
	
	auto& chunked_points = point_server_ptr->ref_chunks();

	sync_data();
	label_shader_manager& sm = ref_label_shader_manager(ctx);
	auto& prog = sm.get_point_collector(ctx);
	prog.set_uniform(ctx, "point_group_mask", label_groups);

	glBindBufferBase(GL_SHADER_STORAGE_BUFFER, label_shader_manager::labels_pos, chunked_points.get_attribute(label_attribute_id).buffer_name());

	std::unordered_map<ivec3, GLuint, int24_ivec3_hasher> result_buffers;

	//run compute shader
	prog.enable(ctx);

	for (auto i_v_pair : chunked_points) {
		GLuint size_data = 0;
		auto& ix = i_v_pair.first;
		auto& ch = i_v_pair.second;
		glCreateBuffers(1, &result_buffers[ix]);
		glNamedBufferData(result_buffers[ix], (ch->size() + 1) * sizeof(GLuint), nullptr, GL_DYNAMIC_READ);
		glNamedBufferSubData(result_buffers[ix], 0, sizeof(GLuint), &size_data);
		glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, result_buffers[ix]);
		glBindBufferBase(GL_SHADER_STORAGE_BUFFER, label_shader_manager::point_id_pos, ch->id_buffer());
		prog.set_uniform(ctx, "batch_size", ch->size());
		glDispatchCompute((ch->size() / 256) + 1, 1, 1);
	}

	glMemoryBarrier(GL_ALL_BARRIER_BITS);
	
	//collect compute shader results
	for (auto i_v_pair : chunked_points) {
		auto& ix = i_v_pair.first;
		auto& ch = i_v_pair.second;
		//auto buf = result_buffers[ix];
		GLuint* results = static_cast<GLuint*>(glMapNamedBufferRange(result_buffers[ix], 0, sizeof(GLuint) * (ch->size() + 1), GL_MAP_READ_BIT));
		if (!results) {
			glDeleteBuffers(1, &result_buffers[ix]);
			continue;
		}

		GLuint results_size = results[0];
		++results;

		const GLuint max_results = static_cast<GLuint>(ch->size());
		if (results_size > max_results) {
			std::cerr << "collect_points: clamping invalid results_size=" << results_size
				<< " to chunk size=" << max_results << "\n";
			results_size = max_results;
		}

		for (GLuint i = 0; i < results_size; ++i) {
			GLuint local_ix = results[i];
			if (local_ix >= static_cast<GLuint>(ch->size())) {
				continue;
			}
			collected.first.push_back(ch->point_at(static_cast<int>(local_ix)));
			collected.second.push_back(ch->id_at(static_cast<int>(local_ix)));
		}

		glUnmapNamedBuffer(result_buffers[ix]);
		glDeleteBuffers(1, &result_buffers[ix]);
	}

	return collected;
}

void pointcloud_labeling_tool::update_clod_parameters_label()
{
	//update text label
	std::array<char, 512> buff;
	auto& style = source_point_cloud.ref_render_style();
	std::snprintf(buff.data(), buff.size(), clod_parameters_template_str.data(), style.CLOD, style.scale, style.spacing, style.pointSize, style.min_millimeters);
	text_labels.update_label_text(clod_parameters_label_id, std::string(buff.data()));
	text_labels.place_label(clod_parameters_label_id,
		left_tool_label_offset, tool_label_ori, CS_LEFT_CONTROLLER, LA_RIGHT, tool_label_scale);
}

///
void pointcloud_labeling_tool::move_points_to_clipboard(std::vector<LODPoint>& points, std::vector<GLuint>& point_ids, GLint* point_labels) {
	// allocate space in clipboard
	std::unique_ptr<point_cloud_record> tmp_pcr = std::make_unique<point_cloud_record>();
	auto& serv = ref_point_cloud_server(*this->get_context());
	tmp_pcr->scale = serv.ref_point_cloud_scale();
	tmp_pcr->rotation = quat(cgv::math::rotate3_rpy(serv.ref_point_cloud_rotation()));
	pct::point_cloud_record* pcr_ptr = tmp_pcr.get();
	
	// create point_cloud object later stored in the point_cloud_record
	std::unique_ptr<point_cloud> tmp = std::make_unique<point_cloud>();
	tmp->resize(std::min(points.size(), point_ids.size()));
	tmp->create_colors();
	tmp->resize_lods();
	tmp->resize_labels();
	tmp->ref_point_cloud_scale() = serv.ref_point_cloud_scale();
	tmp->ref_point_cloud_position() = source_point_cloud.ref_point_cloud_position();
	tmp->ref_point_cloud_rotation() = serv.ref_point_cloud_rotation();
	int nr_points = tmp->get_nr_points();
	const auto num_labels = static_cast<GLuint>(point_server_ptr->ref_chunks().num_points());
	
	for (int i = 0; i < nr_points;++i) {
		tmp->pnt(i) = points[i].position();
		tmp->clr(i) = points[i].color();
		const GLuint point_id = point_ids[i];
		if (point_id < num_labels) {
			tmp->label(i) = make_label(remove_label_group(point_labels[point_id]), point_label_group::VISIBLE);
		}
		else {
			tmp->label(i) = make_label(0, point_label_group::VISIBLE);
		}
	}
	
	//create a scaled preview
	std::vector<vec3> point_positions;
	std::vector<rgb8> point_colors;
	palette.generate_preview(*tmp, point_positions, point_colors, 0);

	//move lod points to clipboard 
	pcr_ptr->cached_lod_points.swap(points);
	
	//store preview in palette only if the clipboard preview point cloud exists
	if (palette_clipboard_point_cloud_id >= 0) {
		palette.replace_pointcloud(palette_clipboard_point_cloud_id, point_positions.data(), point_colors.data(), point_positions.size());
	}
	//store selected points in clipboard
	pcr_ptr->points.swap(tmp);
	pcr_ptr->compute_centroid();

	// move point cloud to clip board
	try {
		palette_clipboard_record_id = clipboard_ptr->move_from(tmp_pcr);
	}
	catch (record_alloc_error& err) {
		//replace instead
		pct::point_cloud_record* pcr_rptr = clipboard_ptr->get_by_id(palette_clipboard_record_id);
		if (pcr_rptr) {
			*pcr_rptr = std::move(*err.moved_record);
			pcr_rptr->compute_centroid();
			clipboard_ptr->update(palette_clipboard_record_id);
			std::cout << "clipboard: Full! Can't allocate new slot, replaced last entry instead\n";
		}
		else {
			std::cerr << "clipboard: Full and failed to replace invalid/deleted record with id=" << palette_clipboard_record_id << "\n";
			return;
		}
	}
}

void pointcloud_labeling_tool::copy_points_to_clipboard(std::vector<LODPoint>& points, std::vector<GLuint>& point_ids, GLint* point_labels)
{
	std::unique_ptr<pct::point_cloud_record> pcr_ptr = std::make_unique<point_cloud_record>();
	std::unique_ptr<point_cloud> tmp = std::make_unique<point_cloud>();

	tmp->resize(std::min(points.size(), point_ids.size()));
	tmp->create_colors();
	tmp->resize_lods();
	tmp->resize_labels();
	tmp->ref_point_cloud_scale() = source_point_cloud.ref_point_cloud_scale();
	tmp->ref_point_cloud_position() = source_point_cloud.ref_point_cloud_position();
	tmp->ref_point_cloud_rotation() = source_point_cloud.ref_point_cloud_rotation();
	int nr_points = tmp->get_nr_points();
	const auto num_labels = static_cast<GLuint>(point_server_ptr->ref_chunks().num_points());

	for (int i = 0; i < nr_points; ++i) {
		tmp->pnt(i) = points[i].position();
		tmp->clr(i) = points[i].color();
		const GLuint point_id = point_ids[i];
		if (point_id < num_labels) {
			tmp->label(i) = make_label(remove_label_group(point_labels[point_id]), point_label_group::VISIBLE);
		}
		else {
			tmp->label(i) = make_label(0, point_label_group::VISIBLE);
		}
	}
	
	pcr_ptr->points.swap(tmp);
	
	std::vector<vec3> point_positions;
	std::vector<rgb8> point_colors;

	pcr_ptr->compute_centroid();

	palette::generate_preview(*pcr_ptr->points, point_positions, point_colors);

	//store preview in palette only if the clipboard preview point cloud exists
	if (palette_clipboard_point_cloud_id >= 0) {
		palette.replace_pointcloud(palette_clipboard_point_cloud_id, point_positions.data(), point_colors.data(), point_positions.size());
	}
	try {
		palette_clipboard_record_id = clipboard_ptr->move_from(pcr_ptr);
	}
	catch (record_alloc_error& err) {
		//replace instead
		pct::point_cloud_record* pcr_rptr = clipboard_ptr->get_by_id(palette_clipboard_record_id);
		if (pcr_rptr) {
			*pcr_rptr = std::move(*err.moved_record);
			pcr_rptr->compute_centroid();
			clipboard_ptr->update(palette_clipboard_record_id);
		}
	}
}

void pointcloud_labeling_tool::on_copy_points() {
	auto& chunked_points = point_server_ptr->ref_chunks();

	auto& collected = collect_points(*this->get_context(), (int)point_label_group::SELECTED_BIT);
	auto& labels_ref = chunked_points.get_attribute(label_attribute_id);
	labels_ref.download();
	//copy_points_to_clipboard(collected.first, collected.second, labels_ref.data<GLint>());
	move_points_to_clipboard(collected.first,collected.second, labels_ref.data<GLint>());
}

void pointcloud_labeling_tool::on_load_clipboard_point_cloud()
{
	point_cloud tmp;
	std::string fn = cgv::gui::file_open_dialog("source point cloud(*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd)", "Point cloud files:*.obj;*.pobj;*.ply;*.bpc;*.lpc;*.xyz;*.pct;*.points;*.wrl;*.apc;*.pnt;*.txt;*.las;*.pcd;");
	if (fn.empty())
		return;

	//read new pointcloud	
	tmp.read(fn);
	tmp.create_colors();

	std::vector<indexed_point> i_lod_points(tmp.get_nr_points());
	int nr_points = i_lod_points.size();
	std::vector<GLint> labels(nr_points);

	for (int i = 0; i < nr_points; ++i) {
		indexed_point p;
		p.position() = tmp.pnt(i);
		p.color() = tmp.clr(i);
		p.index = i;
		i_lod_points[i] = p;
		if (tmp.has_labels())
			labels[i] = tmp.label(i);
		else
			labels[i] = make_label(0, point_label_group::VISIBLE);
	}

	auto& lod_generator = cgv::pointcloud::octree::ref_octree_lod_generator<pct::indexed_point>();
	i_lod_points = lod_generator.generate_lods(i_lod_points);

	std::vector<LODPoint> lod_points(i_lod_points.size());
	std::vector<GLuint> point_ids(i_lod_points.size());
	int nr_lod_points = lod_points.size();
	for (int i = 0; i < nr_points; ++i) {
		lod_points[i] = i_lod_points[i];
		point_ids[i] = i_lod_points[i].index;
	}
	move_points_to_clipboard(lod_points, point_ids, labels.data());
	//copy_points_to_clipboard(lod_points, point_ids, labels.data());
}

///
void pointcloud_labeling_tool::rollback_last_operation(cgv::render::context& ctx, bool from_palette) {
	// Avoid interleaving undo with an ongoing brush stroke on the right trigger (the palette click itself is a trigger press).
	if (!from_palette && is_labeling_mode(interaction_mode) && point_editing_tool == pallete_tool::PT_BRUSH) {
		const vr::vr_kit_state* state_ptr = vr_view_ptr ? vr_view_ptr->get_current_vr_state() : nullptr;
		if (state_ptr && (start_l || state_ptr->controller[0].axes[2] > 0.25f || state_ptr->controller[1].axes[2] > 0.25f))
			return;
	}
	// Unified chronological undo: always pop the newest entry regardless of mode
	if (!cp_undo_buffer.empty()) {
		// Active (unconfirmed) CP session — cancel the preview
		cp_restore_labels(cp_undo_buffer);
		cp_preview_dirty = false;
		std::cout << "[CP] Undo: cancelled active preview.\n";
		return;
	}
	if (!unified_undo_stack.empty()) {
		UndoEntry entry = std::move(unified_undo_stack.back());
		unified_undo_stack.pop_back();
		if (entry.is_cp) {
			// CP confirmed label — restore CPU-side label buffer
			const size_t restored = entry.cpu_labels.size();
			cp_restore_labels(entry.cpu_labels);
			std::cout << "[CP] Undo: restored " << restored << " points.\n";
			instance_to_semantic.erase(instance_counter - 1);
			if (instance_counter > 1) { instance_counter--; recompute_instance_label(); }
		} else {
			// Painter / sculpt label — delegate to GPU history
			if (point_cloud_interaction_settings.enable_history)
				history_ptr->rollback_last_operation(ctx);
		}
		return;
	}
	// Nothing left to undo
	std::cout << "[Undo] Nothing to undo.\n";
}
///
void pointcloud_labeling_tool::sync_data(int flags)
{
	auto& chunked_points = point_server_ptr->ref_chunks();

	chunked_points.download_buffers();
}

void pointcloud_labeling_tool::copy_chunks_to_point_cloud(point_cloud& dest, std::vector<unsigned>* id_translation_table) {
	int chunks_i = 0, pc_i = 0;
	
	auto& chunked_points = point_server_ptr->ref_chunks();

	size_t num_points = chunked_points.num_points();
	dest.resize(num_points);
	if (!dest.has_lods())
		dest.resize_lods();
	if (!dest.has_labels())
		dest.resize_labels();
	if (!dest.has_colors())
		dest.create_colors();
	
	auto& point_labels = chunked_points.get_attribute(label_attribute_id);
	//translation table for point ids
	if (id_translation_table)
		id_translation_table->resize(point_labels.size(), -1);

	if (dest.has_colors() && dest.has_labels() && dest.has_lods()) {
		for (auto& index_chunk_pair : chunked_points) {
			auto& ch = *index_chunk_pair.second;
			for (int i = 0; i < ch.size();++i) {
				auto& pnt = ch.points[i];
				auto& id = ch.point_ids[i];
				if (id != -1 && point_labels.data<GLint>()[id] != (GLint)point_label_group::DELETED) {
					dest.pnt(pc_i) = pnt.position();
					dest.clr(pc_i) = pnt.color();
					dest.lod(pc_i) = pnt.level();
				
					if (id_translation_table)
						(*id_translation_table)[id] = pc_i;
					dest.label(pc_i) = remove_label_group(point_labels.data<GLint>()[id]);
					++pc_i;
				}
			}
		}
		dest.resize(pc_i);
	}
}

void pointcloud_labeling_tool::update_interaction_mode(const InteractionMode im) {
	// Clean up sculpt marker if leaving LABELING_2 with an active sculpt session
	if (interaction_mode == (int)InteractionMode::LABELING_2 && im != (InteractionMode)interaction_mode && sculpt_marker_applied) {
		point_server_ptr->ref_interaction_settings() = point_cloud_interaction_settings;
		point_server_ptr->ref_interaction_settings().enable_history = false;
		// Restore VISIBLE to all hidden points using marker bit
		GLint restore_label = make_label(0, (uint32_t)point_label_group::VISIBLE);
		point_server_ptr->label_all_points(restore_label, SCULPT_MARKER_BIT, 0, point_label_operation::OR);
		// Remove marker bit from all points
		GLint clear_marker = ~make_label(0, (uint32_t)SCULPT_MARKER_BIT);
		point_server_ptr->label_all_points(clear_marker, (GLint)point_label_group::GROUP_MASK, 0, point_label_operation::AND);
		// Checkpoint so marker history entries are properly bounded
		if (point_cloud_interaction_settings.enable_history) {
			history_ptr->add_rollback_operation();
			UndoEntry _he; _he.is_cp = false;
			unified_undo_stack.push_back(std::move(_he));
		}
		sculpt_marker_applied = false;
	}
	// Discard CP session if leaving LABELING_3
	if (interaction_mode == (int)InteractionMode::LABELING_3 && im != (InteractionMode)interaction_mode && (cp_session_active || !cp_undo_buffer.empty())) {
		// Restore preview labels
		cp_restore_labels(cp_undo_buffer);
		cp_control_points.clear();
		cp_session_active = false;
		cp_clear_rays();
		cp_hover_index = -1;
		cp_preview_dirty = false;
		std::cout << "[CP] Session discarded on mode switch.\n";
	}

	interaction_mode = (int)im;
	set_mode_dropdown_open(false);
	// set state for CONFIG mode
	if (im == InteractionMode::CONFIG) {
		tool_help_label_allways_drawn[InteractionMode::CONFIG][1] = true;
		tool_help_label_allways_drawn[InteractionMode::CONFIG][0] = true;

		spacing_tool_enabled = (config_mode_tool == (int)ConfigModeTools::CMT_PointSpacingProbe);
		if (spacing_tool_enabled) {
			tool_help_label_id[InteractionMode::CONFIG][1] = spacing_tool_label_id;
			tool_help_label_id[InteractionMode::CONFIG][0] = -1;
		} 
		else {
			tool_help_label_id[InteractionMode::CONFIG][1] = config_help_label_id;
			tool_help_label_allways_drawn[InteractionMode::CONFIG][1] = false;
			tool_help_label_id[InteractionMode::CONFIG][0] = clod_parameters_label_id;
			update_clod_parameters_label();
		}
	}
	else {
		spacing_tool_enabled = false;
	}
	
	
	update_help_labels(im);
	update_controller_labels();

	// Hide palette top toolbar (shape selection) in LABELING_3 — only the ray is used
	set_palette_toolbar_visibilty(im != InteractionMode::LABELING_3);

	// Update interaction mode indicator on left controller
	if (interaction_mode_label_id != (uint32_t)-1) {
		const char* mode_names[] = { "TELEPORT", "PAINTER", "SCULPT", "CTRL-PTS", "CONFIG" };
		int idx = (int)im;
		const char* name = (idx >= 0 && idx < 5) ? mode_names[idx] : "UNKNOWN";
		text_labels.update_label_text(interaction_mode_label_id, name);
		text_labels.place_label(interaction_mode_label_id,
			vec3(0.0, 0.0, -0.04), tool_label_ori, CS_LEFT_CONTROLLER, LA_CENTER, tool_label_scale);
	}

	// Update mode-exclusive shortcut button labels and visibility
	{
		const bool in_paint  = (im == InteractionMode::LABELING);
		const bool in_sculpt = (im == InteractionMode::LABELING_2);
		const bool in_cp     = (im == InteractionMode::LABELING_3);
		const bool show_size_inout = (in_paint || in_sculpt);

		auto resolve_button_icon = [&](const std::string& file_name) -> const std::string& {
			return this->resolve_button_icon(file_name);
		};
		const std::string size_up_image   = resolve_button_icon("SIZE_UP_BUTT.png");
		const std::string size_down_image = resolve_button_icon("SIZE_DOWN_BUTT.png");
		const std::string plus_image      = resolve_button_icon("PLUS_BUTT.png");
		const std::string minus_image     = resolve_button_icon("MINUS_BUTT.png");
		const std::string in_image        = resolve_button_icon("IN_BUTT.png");
		const std::string out_image       = resolve_button_icon("OUT_BUTT.png");
		const std::string cp_add_image    = resolve_button_icon("CP_ADD.png");
		const std::string cp_del_image    = resolve_button_icon("CP_DEL.png");

		// Row 1 pos 0: +SZ (paint/sculpt), +VAL (CP)
		// Row 1 pos 1: -SZ (paint/sculpt), -VAL (CP)
		// Row 2 pos 2: IN (paint/sculpt), ADD P (CP)
		// Row 2 pos 3: OUT (paint/sculpt), DEL P (CP)
		const char* row_labels[4] = {
			in_cp ? "+VAL" : (show_size_inout ? "+SZ"  : ""),
			in_cp ? "-VAL" : (show_size_inout ? "-SZ"  : ""),
			in_cp ? "ADD P": (show_size_inout ? "IN"   : ""),
			in_cp ? "DEL P": (show_size_inout ? "OUT"  : "")
		};
		for (int p = 0; p < 4; ++p) {
			int id = palette.get_shortcut_id(p);
			if (palette.object_id_is_valid(id)) {
				palette.set_label_text(id, row_labels[p]);
				if (p == 0)
					palette.set_object_button_image_file(id, in_cp ? plus_image : size_up_image);
				else if (p == 1)
					palette.set_object_button_image_file(id, in_cp ? minus_image : size_down_image);
				else if (p == 2)
					palette.set_object_button_image_file(id, in_cp ? cp_add_image : in_image);
				else
					palette.set_object_button_image_file(id, in_cp ? cp_del_image : out_image);
			}
		}
		// Row 1 pos 12: CP param toggle — visible only in CP mode
		{
			palette.set_object_visibility(palette.get_cp_equation_id(), in_cp);
			int id = palette.get_shortcut_id(12);
			palette.set_object_visibility(id, in_cp);
			if (in_cp && palette.object_id_is_valid(id)) {
				static const char* pnames[4] = { "Omega", "alpha_p", "alpha_n", "alpha_c" };
				char buf[48];
				if (cp_selected_param == 0)
					std::snprintf(buf, sizeof(buf), "%d/4\n%s: %d", cp_selected_param + 1, pnames[cp_selected_param], (int)cp_Omega_max);
				else {
					float val = (cp_selected_param == 1) ? cp_alpha_p : (cp_selected_param == 2) ? cp_alpha_n : cp_alpha_c;
					std::snprintf(buf, sizeof(buf), "%d/4\n%s: %.2f", cp_selected_param + 1, pnames[cp_selected_param], val);
				}
				palette.set_label_text(id, buf); // set_label_text also calls show_label internally
			} else {
				palette.hide_object_label(id); // ensure text label is hidden when not in CP mode
			}
			refresh_dynamic_button_icons();
		}
		// Row 6 (positions 10-11): COMMIT/CANCEL in every labeling mode
		{
			const bool row6_active = (in_paint || in_sculpt || in_cp);
			const char* r6_labels[2] = { row6_active ? "COMMIT" : "", row6_active ? "CANCEL" : "" };
			for (int i = 0; i < 2; ++i) {
				int id = palette.get_shortcut_id(10 + i);
				palette.set_object_visibility(id, true);
				if (row6_active && palette.object_id_is_valid(id))
					palette.set_label_text(id, r6_labels[i]); // set_label_text also calls show_label
				else
					palette.hide_object_label(id);
			}
		}
		// CONFIG right menu, first row: the +/- pair follows the active tool like the right stick
		{
			const bool probe = (config_mode_tool == (int)ConfigModeTools::CMT_PointSpacingProbe);
			int id = palette.get_mode_button_id(vrui::label_palette::MB_CFG_VALUE_UP);
			if (palette.object_id_is_valid(id)) {
				palette.set_label_text(id, probe ? "+RAD" : "+CLOD");
				palette.set_object_button_image_file(id, probe ? size_up_image : plus_image);
			}
			id = palette.get_mode_button_id(vrui::label_palette::MB_CFG_VALUE_DOWN);
			if (palette.object_id_is_valid(id)) {
				palette.set_label_text(id, probe ? "-RAD" : "-CLOD");
				palette.set_object_button_image_file(id, probe ? size_down_image : minus_image);
			}
		}
		refresh_teleport_sp_label();
		refresh_palette_panel_visibility();
		palette.set_palette_changed();
	}
}

void pointcloud_labeling_tool::rescale_point_cloud(float new_scale)
{
	float old_scale = point_server_ptr->ref_point_cloud_scale();
	float old_clod_scale = source_point_cloud.ref_render_style().scale;
	float old_min_millis = source_point_cloud.ref_render_style().min_millimeters;
	//hint: do not use the transformation information from source_pc, these are not directly used for the model transform
	point_server_ptr->ref_point_cloud_scale() = std::max<float>(0.0001f, new_scale);
	source_point_cloud.ref_render_style().scale = std::max<float>(0.0001f, new_scale);
	source_point_cloud.ref_render_style().min_millimeters = source_point_cloud.ref_render_style().min_millimeters * ((double)point_server_ptr->ref_point_cloud_scale() / (double)old_scale);

	update_member(&source_point_cloud.ref_render_style().min_millimeters);
	update_member(&source_point_cloud.ref_render_style().scale);
}

bool pointcloud_labeling_tool::teleport_ray(const vec3& direction, const vec3& origin, const float ray_radius)
{
	float t;
	vec3 p;
	if (point_server_ptr->raycast_points(direction, origin, ray_radius, t, p)) {
		// Just exit overview mode without restoring the cloud transformation
		overview_mode = false;

		vec3 new_position = vr_view_ptr->get_tracking_origin() + (p - origin);
		vr_view_ptr->set_tracking_origin(new_position);
		//std::cout << "teleported to " << p.x() << "," << p.y() << "," << p.y() << "\n";
		return true;
	}
	return false;
}

void pointcloud_labeling_tool::swap_point_cloud(point_cloud_record& other) {
	sync_data();
	//swap name
	std::swap(source_name, point_cloud_registration.ref_name());
	//copy points from chunks
	std::vector<unsigned> id_to_offset;
	copy_chunks_to_point_cloud(source_point_cloud, &id_to_offset);
	//swap point cloud
	{
		point_cloud tmp;
		tmp = std::move(source_point_cloud);
		source_point_cloud = std::move(*other.points);
		*other.points = std::move(tmp);
		prepare_point_cloud();
	}
	// swap history
	auto tmp_h = history_ptr->make_storeable_copy();
	if (other.stored_history.capacity() == 0) {
		other.stored_history.set_capacity(history_ptr->capacity());
	}
	history_ptr->restore(other.stored_history);
	other.stored_history = std::move(tmp_h);
	//fix point id in history buffer
	for (int i = 0; i < other.stored_history.history_buffer.size(); ++i) {
		auto& op_ref = other.stored_history.history_buffer[i];
		if (op_ref.index >= id_to_offset.size())
			op_ref.index = -1;
		else
			op_ref.index = id_to_offset[op_ref.index];

	}
}

void pointcloud_labeling_tool::on_traject_hmd_cb()
{
	if (!tra_hmd)
		tra_hmd = true;
	else
		tra_hmd = false;
}

bool pointcloud_labeling_tool::hasEnding(std::string const& str, std::string const& ending) {
	if (str.length() >= ending.length()) {
		return str.compare(str.length() - ending.length(), ending.length(), ending) == 0;
	}
	return false;
}

void pointcloud_labeling_tool::on_save_hmd_tra_cb()
{
	const std::string file_ending = ".vrhmd";
	std::string fn = cgv::gui::file_save_dialog("base file name", "hmd configurations(vrhmd):*.vrhmd");
	if (!hasEnding(fn, file_ending)) {
		fn.append(file_ending);
	}
	if (fn.empty())
		return;
	save_hmd_tra(fn);
}

/// generate a new drawing file name
std::string pointcloud_labeling_tool::get_new_tra_file_name()
{
	int i = (int)draw_file_names.size() - 1;
	std::string file_name;
	do {
		++i;
		file_name = "hmd_tra_";
		std::string s = cgv::utils::to_string(i);
		while (s.length() < 5)
			s = std::string("0") + s;
		file_name += s + ".vrhmd";
	} while (cgv::utils::file::exists(draw_file_path + "/" + file_name));
	return file_name;
}

bool pointcloud_labeling_tool::save_hmd_tra(const std::string& fn)
{
	std::stringstream data;

	for (size_t i = 0; i < trajectory_points.size(); ++i) {
		//format: BOX <box.min_p> <box.max_p> <trans> <rot> <col>
		const vec3& hmd_trans = trajectory_points[i];
		const quat& hmd_rot = trajectory_orientation[i];
		const vec4& hmd_color = trajectory_color[i];
		std::string direction = "";
		/*float diff = std::abs(trajectory_points.at(i).y() - tra_las_points.at(i).y());
		quat qd = trajectory_orientation.at(i).conj() * tra_las_ori.at(i);
		float phi = atan2(2 * (qd.w() * qd.x() + qd.y() * qd.z()), 1 - 2 * (qd.x() * qd.x() + qd.y() * qd.y()));  // X axis
		float theta = asin(2 * (qd.w() * qd.y() - qd.z() * qd.x()));        // y axis
		float psi = atan2(2 * (qd.w() * qd.z() + qd.x() * qd.y()), 1 - 2 * (qd.y() * qd.y() + qd.z() * qd.z()));   // z axis
		if (theta > 0.f)
		{
			direction = "right";
		}
		else if (theta <= 0.f)
		{
			direction = "left";
		}*/
		data << "HMD "
			<< hmd_trans << " "
			<< hmd_rot << " "
			<< hmd_color << " "
			<< '\n';
	}
	std::string s = data.str();
	if (!cgv::utils::file::write(fn, s.data(), s.size())) {
		std::cerr << "vr_hmd_tra::save_hmd_tra: failed writing data to file: " << fn;
	}
	return true;
}

bool pointcloud_labeling_tool::load_hmd_tra(const std::string fn) {
	clear_hmd_tra();
	std::string data;
	if (!cgv::utils::file::read(fn, data)) {
		std::cerr << "vr_hmd_tra::load_hmd_tra: failed reading data from file: " << fn << '\n';
		return false;
	}
	std::istringstream f(data);
	std::string line;

	while (!f.eof()) {
		std::getline(f, line); 	//read a line
		std::istringstream l(line);
		std::string sym;

		vec3 last_trajectory_point;
		quat last_trajectory_orientation;

		if (!l.eof()) {
			getline(l, sym, ' '); //get the first symbol determing the type
			if (sym == "HMD") { //in case of a HMD
				std::string direction;
				vec3 pos;
				quat rot;
				cgv::math::fvec<float, 4> clr;
				l >> pos;
				l >> rot;
				l >> clr;

				trajectory_points.push_back(pos);
				trajectory_orientation.push_back(rot);
				trajectory_color.push_back(clr);
			}
		}
	}

	//recreate tra_las_point and tra_las_ori
	if (trajectory_points.size() > 0) {
		tra_las_points.resize(trajectory_points.size());
		tra_las_ori.resize(trajectory_points.size());
		int i = trajectory_points.size() - 1;
		while (i > 0) {
			tra_las_points[i] = trajectory_points[i - 1];
			tra_las_ori[i] = trajectory_orientation[i - 1];
			--i;
		}
		tra_las_points[0] = trajectory_points[0];
		tra_las_ori[0] = trajectory_orientation[0];
		return true;
	}
	return false;
}

void pointcloud_labeling_tool::draw_hmd_tra(std::vector<vec3>& hmd_translations, std::vector<vec4>& hmd_colors) {
	vec4 color;
	//add start and end point of each correspondence in world coordinates to points
	for (int i = 0; i < trajectory_points.size(); ++i) {
		hmd_translations.push_back(tra_las_points.at(i));
		hmd_translations.push_back(trajectory_points.at(i));
		float diff = trajectory_points.at(i).y() - tra_las_points.at(i).y();
		/*quat qd = trajectory_orientation.at(i).conj() * tra_las_ori.at(i);
		float phi = atan2(2 * (qd.w() * qd.x() + qd.y() * qd.z()), 1 - 2 * (qd.x() * qd.x() + qd.y() * qd.y()));  // X axis
		float theta = asin(2 * (qd.w() * qd.y() - qd.z() * qd.x()));        // y axis
		float psi = atan2(2 * (qd.w() * qd.z() + qd.x() * qd.y()), 1 - 2 * (qd.y() * qd.y() + qd.z() * qd.z()));   // z axis*/
		if (diff > 0.0f)
		{
			color = vec4(1.0, 1.0, 0.0, 0.8);
			hmd_colors.push_back(color);
			hmd_colors.push_back(color);
		}
		else if (diff <= 0.0f)
		{
			color = vec4(0.0, 1.0, 0.0, 0.8);
			hmd_colors.push_back(color);
			hmd_colors.push_back(color);
		}
	}
}

void pointcloud_labeling_tool::clear_hmd_tra() {
	tra_las_points.clear();
	tra_las_ori.clear();
	trajectory_points.clear();
	trajectory_orientation.clear();
	trajectory_color.clear();
}

void pointcloud_labeling_tool::restore_trajectory_file_list(const std::string& dir)
{
	void* hdl = cgv::utils::file::find_first(dir + "/*.vrhmd");
	while (hdl) {
		if (!cgv::utils::file::find_directory(hdl)) {
			draw_file_names.push_back(cgv::utils::file::find_name(hdl));
		}
		hdl = cgv::utils::file::find_next(hdl);
	}
}

void pointcloud_labeling_tool::read_depth_buffer() {
	GLuint fbo_nml = -1;
	glGenFramebuffers(1, &fbo_nml);
	glBindFramebuffer(GL_FRAMEBUFFER, fbo_nml);
	// Bind G-buffer framebuffers and textures
	glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, 1, 0);
	glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, GL_TEXTURE_2D, 2, 0);
	glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, 3, 0);

	// Set viewport to the size of your buffers
	glViewport(0, 0, 720, 1080);

	// Use your deferred rendering shader program for the first pass
	//glUseProgram(deferredRenderingShader);

	// Render your scene
	// In the vertex shader, pass position and normal to the fragment shader
	// In the fragment shader, output position, normal, and depth to the G-buffer textures
	// The depth can be obtained using gl_FragCoord.z, which contains the depth value [0, 1]

	// After rendering, unbind G-buffer framebuffer
	glBindFramebuffer(GL_FRAMEBUFFER, 0);

}

void pointcloud_labeling_tool::create_gui()
{
	//auto start_g = std::chrono::steady_clock::now();

	add_decorator("Point cloud", "heading", "level=1");
	connect_copy(add_button("load point cloud","tooltip='read a pointcloud from file'")->click, rebind(this, &pointcloud_labeling_tool::on_load_point_cloud_cb));

	add_member_control(this, "old label format", file_contains_label_groups, "check",
			"tooltip='Affects only loading. Previous versions of this application stored the point labels as they were in memory to the file. But newer versions remove temporary markings before storing, which leads to a different interpretation of the label attribute.'");
	std::string mode_defs = "enums='random=2;octree=1'";
	connect_copy(add_control("lod generator", (DummyEnum&)preparation_settings.lod_mode, "dropdown", mode_defs)->value_change,
		rebind(this, &pointcloud_labeling_tool::on_lod_mode_change));

	connect_copy(add_button("save point cloud")->click, rebind(this, &pointcloud_labeling_tool::on_save_point_cloud_cb));
	connect_copy(add_button("clear point cloud", 
		"tooltip='replaces the active pointcloud with an empty one'")->click, rebind(this, &pointcloud_labeling_tool::on_clear_point_cloud_cb));
	add_member_control(this, "dedupe points on lod generation", preparation_settings.allow_point_deduplication, "check",
		"tooltip='remove/merge points with almost the same coordinates when adding LoD'");
	add_decorator("Labels", "heading", "level=2");
	connect_copy(add_button("load s3d labels", "tooltip='read labels from a file'")->click, rebind(this, &pointcloud_labeling_tool::on_load_s3d_labels_cb));
	connect_copy(add_button("store s3d labels", "tooltip='write labels line wise as ASCII text to a file'")->click, rebind(this, &pointcloud_labeling_tool::on_store_s3d_labels_cb));
	connect_copy(add_button("load label palette", "tooltip='load different palette labels and colors'")->click, rebind(this, &pointcloud_labeling_tool::on_load_palette_labels));
	add_member_control(this, "instance_multiplier", instance_multiplier, "value_slider", "min=100;max=10000;log=true;ticks=true");
	connect_copy(add_button("random lpc", "tooltip='create a random cube shaped point cloud'")->click, rebind(this, &pointcloud_labeling_tool::on_generate_large_pc_cb));

	add_member_control(this, "adapt CLOD", adapt_clod, "check",
		"tooltip='adapt the clod parameters to current point cloud and GPU'");
	add_view("fps", frame_rate, "view");
	
	std::string toggle_show_labeled_points_only_txt = (visible_point_groups & 1) ? "show labeled point only" : "show all points";
	connect_copy(add_button(toggle_show_labeled_points_only_txt)->click, rebind(this, &pointcloud_labeling_tool::on_toggle_show_labeled_points_only));
	//show surrounding environment
	add_decorator("Environment", "heading", "level=1");
	add_member_control(this, "show environment", world.show_environment, "toggle");
	add_member_control(this, "show table", world.show_table, "toggle");
	add_member_control(this, "show floor", world.show_floor, "toggle");
	add_member_control(this, "show help", always_show_help, "toggle");
	add_member_control(this, "show button labels", show_controller_labels, "toggle");
	add_member_control(this, "show left bar", show_left_bar, "toggle");
	// show lod color and disable main view
	add_decorator("Other", "heading", "level=2");
	add_member_control(this, "disable_main_view", disable_main_view, "toggle");
	connect_copy(add_button("colorize with height")->click, rebind(this, &pointcloud_labeling_tool::colorize_with_height));
	connect_copy(add_button("print point cloud info")->click, rebind(this, &pointcloud_labeling_tool::print_point_cloud_info));

	if (begin_tree_node("Performance", gui_performance, gui_performance)) {
		align("\a");
		align("\b");
	}
	
	if (begin_tree_node("Teleport", gui_teleport, gui_teleport)) {
		align("\a");
		add_member_control(this, "radius", teleport_spere_radius_factor, "value_slider", "min=0.0f;max=0.2f;log=false;ticks=true");
		add_member_control(this, "ray radius", teleport_ray_radius, "value_slider", "min=0.0f;max=0.2f;log=false;ticks=true");
		add_member_control(this, "show ray", show_teleport_ray, "toggle");
		align("\b");
	}
	if (begin_tree_node("Palette", gui_palette, gui_palette)) {
		align("\a");
		add_member_control(this, "position", (DummyEnum&)palette_position, "dropdown",
			"enums='head on=0;right hand=1;left hand=2;floating in view=3'");
		add_member_control(this, "distance", palette_head_distance, "value_slider", "min=0.3;max=1.5;step=0.01;ticks=true");
		add_member_control(this, "height offset", palette_head_height, "value_slider", "min=-0.6;max=0.4;step=0.01;ticks=true");
		add_member_control(this, "panels to the left", palette_split_panels, "check",
			"tooltip='colour, function and mode menus as one block to the left of the forward direction'");
		add_member_control(this, "panel angle", palette_panel_angle_deg, "value_slider", "min=0;max=90;step=1;ticks=true");
		add_member_control(this, "toggle panel drop", palette_toggle_drop, "value_slider", "min=-0.8;max=0.0;step=0.01;ticks=true",
			"tooltip='how far below the side panels the two toggle buttons sit'");
		add_member_control(this, "toggle panel pull", palette_toggle_pull, "value_slider", "min=0.0;max=0.3;step=0.01;ticks=true",
			"tooltip='how much closer to you the bottom toggle panel sits than the side panels'");
		add_member_control(this, "toggle row spacing", palette_toggle_row_scale, "value_slider", "min=0.3;max=1.0;step=0.05;ticks=true",
			"tooltip='vertical spacing of the bottom menu rows, smaller leaves more room above the menu'");
		add_member_control(this, "toggle column spacing", palette_toggle_col_scale, "value_slider", "min=0.3;max=1.0;step=0.05;ticks=true",
			"tooltip='horizontal spacing of the bottom menu buttons, smaller brings them closer together'");
		add_member_control(this, "button tilt", palette_button_tilt, "value_slider", "min=0.0;max=1.0;step=0.05;ticks=true",
			"tooltip='vertical tilt of each button towards the headset centre, 0 keeps panels perfectly vertical'");
		add_member_control(this, "show colour panel", palette_show_colour_panel, "check");
		add_member_control(this, "show function panel", palette_show_function_panel, "check");
		add_member_control(this, "lock side panels", palette_lock_side_panels, "check",
			"tooltip='freeze the colour and function panels in world space; the bottom panel keeps following'");
		add_member_control(this, "follow dead zone", palette_follow_deadband_deg, "value_slider", "min=0;max=90;step=1;ticks=true",
			"tooltip='head rotation that is ignored before the panels start following'");
		add_member_control(this, "follow delay", palette_follow_time, "value_slider", "min=0.0;max=1.0;step=0.01;ticks=true",
			"tooltip='time constant of the turn following filter, 0 follows instantly'");
		align("\b");
	}
	if (begin_tree_node("Rendering", gui_rendering, gui_rendering)) {
		align("\a");
		if (begin_tree_node("CLOD Rendering", gui_clod_rendering, gui_clod_rendering)) {
			align("\a");
			add_member_control(this, "show LODs", color_based_on_lod, "toggle", "tooltip='colorize points based on their LOD, red = high, blue = low'");
			add_member_control(this, "use vr kit as pivot", use_vr_kit_as_pivot, "toggle","tooltip='change the relevant reference point use by the reduction step'");
			add_member_control(this, "point limit", max_points, "value_slider", "min=10000;max=100000000;log=true;ticks=true");

			if (begin_tree_node("CLOD render style", source_point_cloud.ref_render_style(), true)) {
				align("\a");
				add_gui("clod style", source_point_cloud.ref_render_style());
				align("\b");
				end_tree_node(source_point_cloud.ref_render_style());
			}
			add_member_control(this, "keep filtered point count at", clod_controller.targeted_visible_points, "value_slider", "min=1.0;max=4000000.0;log=true;");
			add_member_control(this, "share reduction pass", share_reduction_pass, "check","tooltip='reduce points once per frame and use the result for both eyes'");
			add_member_control(this, "skip chunk frustum culling", skip_frustum_culling, "check", "tooltip='disable chunk level frustum culling for rendering'");
			add_member_control(this, "ext. frustum size", extended_frustum_size, "value_slider", "min=1.0;max=3.0;log=false;ticks=true;tooltip='multiplier for extended frustum if share reduction pass and/or distribute reduction is enabled'");
			add_member_control(this, "distribute\n reduction[frames]", max_reduction_epoch, "value_slider", "min=0;max=10;log=false;ticks=true;tooltip='run incremental reduction spread over multiple frame computations'");
			add_member_control(this, "lights", enable_lights, "check","tooltip = 'enable shading[Broken]'");
			align("\b");
		}
		add_decorator("Point labels", "heading", "level=2");
		add_member_control(this, "use label shader", use_label_prog, "check");
		if (begin_tree_node("Point Groups", visible_point_groups)) {
			align("\a");
			auto ptr_v = add_control<bool>("default group", &default_point_group_control, "check");
			auto ptr_s = add_control<bool>("selected points", &selected_point_group_control, "check");
			auto ptr_l = add_control<bool>("labeled points", &labeled_point_group_control, "check");
			align("\b");
		}
		align("\b");
	}

	if (begin_tree_node("Auto Point Cloud Positioning", gui_scaling, gui_scaling)) {
		add_member_control(this, "auto-scale pointcloud", pointcloud_fit_table, "toggle");
		connect_copy(add_button("put on table")->click, rebind(this, &pointcloud_labeling_tool::on_point_cloud_fit_table));
		//connect_copy(add_button("move point cloud to center")->click, rebind(this, &pointcloud_cleaning_tool::on_move_to_center));
	}

	if (begin_tree_node("Point Cloud Chunking", preparation_settings.auto_chunk_cube_size)) {
		align("\a");
		add_member_control(this, "automatic chunk size", preparation_settings.auto_chunk_cube_size, "check");
		add_member_control(this, "chunks in one direction", preparation_settings.auto_chunk_max_num_chunks, "value_slider", "min=1;max=1000;log=false;ticks=true");
		add_member_control(this, "show chunk bounding boxes", draw_chunk_bounding_boxes, "check");
		add_member_control(this, "chunk cube size", preparation_settings.chunk_cube_size, "value_slider", "min=0.1;max=5.0;log=false;ticks=true");
		connect_copy(add_button("rechunk")->click, rebind(this, &pointcloud_labeling_tool::on_rechunk));
		connect_copy(add_button("disable chunks",
			"tooltip='merge all points into an infinite chunk, this automatically enables skip frustum culling under the render settings'")->click, rebind(this, &pointcloud_labeling_tool::on_make_infinite_chunk));
		
		if (begin_tree_node("cone style", cone_style, false)) {
			align("\a");
			add_gui("cone style", cone_style);
			align("\b");
			end_tree_node(cone_style);
		}
		align("\b");
	}

	if (begin_tree_node("Point Cloud Marking", gui_marking, gui_marking)) {
		align("\a");
		add_member_control(this, "use chunks", point_cloud_interaction_settings.use_chunks, "check",
			"tooltip='This only affects tools! If enabled tools will use the chunk accelleration structure. For rendering without chunks go to \"Point Cloud Chunking\" and make a monolithic chunk'");
		connect_copy(add_button("clear all labels")->click, rebind(this, &pointcloud_labeling_tool::on_clear_all_labels));
		connect_copy(add_button("rollback one step")->click, rebind(this, &pointcloud_labeling_tool::on_rollback_cb));
		add_member_control(this, "enable label history", point_cloud_interaction_settings.enable_history, "check");
		
		if (begin_tree_node("Palette", palette, false)) {
			align("\a");
			add_gui("Palette", palette);
			align("\b");
		}

		if (begin_tree_node("point cloud cleaning", gui_cleaning_tools, false)) {
			add_gui("sphere_style_rhand", sphere_style_rhand);
			add_gui("sphere_style_lhand", sphere_style_lhand);
			end_tree_node(gui_cleaning_tools);
		}
		align("\b");
		end_tree_node(gui_marking);
	}

	if (begin_tree_node("Manual Positioning", source_point_cloud)) {
		add_member_control(this, "model scale", source_point_cloud.ref_point_cloud_scale(), "value_slider", "min=0.1;max=5.0;log=false;ticks=true");
		add_member_control(this, "model position x", source_point_cloud.ref_point_cloud_position().x(), "value_slider", "min=-10.0;max=10.0;log=false;ticks=true");
		add_member_control(this, "model position y", source_point_cloud.ref_point_cloud_position().y(), "value_slider", "min=-10.0;max=10.0;log=false;ticks=true");
		add_member_control(this, "model position z", source_point_cloud.ref_point_cloud_position().z(), "value_slider", "min=-10.0;max=10.0;log=false;ticks=true");
		add_member_control(this, "model rotation x", source_point_cloud.ref_point_cloud_rotation().x(), "value_slider", "min=0.0;max=360;log=false;ticks=true");
		add_member_control(this, "model rotation y", source_point_cloud.ref_point_cloud_rotation().y(), "value_slider", "min=0.0;max=360;log=false;ticks=true");
		add_member_control(this, "model rotation z", source_point_cloud.ref_point_cloud_rotation().z(), "value_slider", "min=0.0;max=360;log=false;ticks=true");
	}
}
#include "lib_begin.h"
#include <cgv/base/register.h>

cgv::base::object_registration<pointcloud_labeling_tool> pointcloud_cleaning_tool_reg("");