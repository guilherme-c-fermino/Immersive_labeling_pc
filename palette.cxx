#include "palette.h"
#include "label_shader_manager.h"
#include "util.h"
#include <cgv/math/ftransform.h>
#include <cgv/math/pose.h>
#include "octree.h"

namespace vrui {
	size_t palette::num_objects() const
	{
		return palette_object_visibility.size();
	}

	cgv::render::shader_program& palette::instanced_rendering_prog()
	{
		static cgv::render::shader_program prog;
		return prog;
	}


	palette::palette()
	{
		point_cloud_style.screen_aligned = true;
		point_cloud_style.point_size = 0.1;
		point_cloud_style.measure_point_size_in_pixel = false;
		p_icon_style.texture_mode = cgv::render::RTM_MULTIPLY_COLOR;
		p_icon_style.blend_rectangles = true;
		p_icon_style.pixel_blend = 1.0f;
		p_icon_style.default_depth_offset = -1e-4f;
		p_icon_style.surface_color = cgv::rgb(1.0f, 1.0f, 1.0f);
		p_icon_style.surface_opacity = 1.0f;
		palette_changed = true;
		last_triggered_object = -1;

		ctx_ptr = nullptr;
	}

	palette::~palette()
	{
	}

	int palette::add_object(const PaletteObject shape, const cgv::vec3& position, const cgv::rgba& color, const PaletteObjectGroup pog)
	{
		int id = palette_object_shapes.size();
		palette_object_shapes.emplace_back(shape);
		palette_object_positions.emplace_back(position);
		palette_object_rotations.emplace_back(1.f, 0.f, 0.f, 0.f); //identity, overridden by set_object_placement
		palette_object_colors.emplace_back(color);
		palette_object_data.emplace_back(nullptr);
		palette_object_visibility.emplace_back(true);
		palette_object_panel.push_back(0);
		palette_object_groups.push_back(pog);
		palette_object_use_button_image.push_back(false);
		palette_object_button_image_files.emplace_back("");
		palette_object_button_textures.emplace_back("uint8[R,G,B,A]");
		palette_object_button_texture_needs_upload.emplace_back(false);
		palette_object_icon_tints.emplace_back(1.0f, 1.0f, 1.0f, 1.0f);
		palette_object_scales.push_back(cgv::vec2(1.0f));
		palette_object_pickable.push_back(true);
		palette_text_label_ids.push_back(-1);
		palette_object_label_scales.push_back(0.2f);
		switch (pog) {
		case POG_TOP_TOOLBAR:
			positions_in_group.push_back(top_toolbar_object_group.size());
			top_toolbar_object_group.push_back(id);
			break;
		case POG_LEFT_TOOLBAR:
			positions_in_group.push_back(left_toolbar_object_group.size());
			left_toolbar_object_group.push_back(id);
			break;
		default:
			positions_in_group.push_back(num_objects() - 1 - top_toolbar_object_group.size() - left_toolbar_object_group.size());
		}
		return id;
	}

	int palette::add_pointcloud(const cgv::vec3* point_positions, const cgv::rgb8* point_colors, const size_t size, const cgv::vec3& position, const cgv::quat& rotation)
	{
		int pc_id = point_clouds_point_positions.size();
		point_cloud_positions.push_back(position);
		point_cloud_rotations.push_back(rotation);
		point_cloud_scales.push_back(1.f);
		point_clouds_point_positions.emplace_back(size);
		point_clouds_point_colors.emplace_back(size);
		point_cloud_array_managers.emplace_back();

		memcpy(point_clouds_point_positions[pc_id].data(), point_positions, size * sizeof(cgv::vec3));
		memcpy(point_clouds_point_colors[pc_id].data(), point_colors, size * sizeof(cgv::rgba8));
		return pc_id;
	}
	
	void palette::replace_pointcloud(const int pc_id, const cgv::vec3* point_positions, const cgv::rgb8* point_colors, const size_t size)
	{
		replace_pointcloud(pc_id, point_positions, point_colors, size, point_cloud_positions[pc_id], point_cloud_rotations[pc_id]);
		palette_changed = true;
	}


	void palette::replace_pointcloud(const int pc_id, const cgv::vec3* point_positions, const cgv::rgb8* point_colors, const size_t size, const cgv::vec3& position, const cgv::quat& rotation)
	{
		point_cloud_positions[pc_id] = position;
		point_cloud_rotations[pc_id] = rotation;
		point_cloud_scales[pc_id] = 1.f;
		point_clouds_point_positions[pc_id].resize(size);
		point_clouds_point_colors[pc_id].resize(size);
		if (size > 0) {
			memcpy(point_clouds_point_positions[pc_id].data(), point_positions, size * sizeof(vec3));
			memcpy(point_clouds_point_colors[pc_id].data(), point_colors, size * sizeof(cgv::rgb8));
		}
		palette_changed = true;
	}

	void palette::set_function(object_funct& funct)
	{
		palette_picking_function = funct;
	}

	const std::vector<int>& palette::left_toolbar()
	{
		return left_toolbar_object_group;
	}


	int palette::pick_object(const cgv::vec3& pnt, const cgv::mat34& palette_pose, float& dist)
	{
		vec3 picking_position_rhand = pnt;
		dist = std::numeric_limits<float>::max();
		for (int i = 0; i < palette_object_positions.size(); i++) {
			// a hidden object (or one on a hidden panel) must not be pickable
			if (!object_is_visible(i) || !palette_object_pickable[i])
				continue;
			vec3 object_position = palette_pose * palette_object_positions[i].lift();
			float cur_dist = (object_position - picking_position_rhand).length();
			if (cur_dist < p_sphere_style.radius) {
				dist = cur_dist;
				return i;
			}
		}
		return -1;
	}

	int palette::trigger_object(const cgv::vec3& pnt, const cgv::mat34& palette_pose, float& dist, bool only_once_between_objects)
	{
		// check for picked object
		int nearest_palette_idx = pick_object(pnt, palette_pose, dist);
		//call the palette objects function (does nothing if an invalid id is passed)
		if (only_once_between_objects) {
			if (last_triggered_object != nearest_palette_idx) {
				trigger_function(nearest_palette_idx);
			}
		}
		else {
			trigger_function(nearest_palette_idx);
		}
		
		last_triggered_object = nearest_palette_idx;
		return nearest_palette_idx;
	}

	palette::hover_result palette::hover_test(const cgv::vec3& pnt, const cgv::mat34& palette_pose, float front, float behind, float margin, float tolerance) const
	{
		// the cursor floats just in front of the icons (icons sit at +0.008 along the button normal)
		static constexpr float cursor_surface_offset = 0.012f;
		hover_result result;
		const vec3 d = pnt - vec3(palette_pose.col(3));
		const vec3 local(dot(vec3(palette_pose.col(0)), d), dot(vec3(palette_pose.col(1)), d), dot(vec3(palette_pose.col(2)), d));
		float best_depth = std::numeric_limits<float>::max();
		const int n = (int)std::min({ palette_object_positions.size(), palette_object_rotations.size(),
			palette_object_scales.size(), palette_object_pickable.size() });
		for (int i = 0; i < n; ++i) {
			if (!object_is_visible(i))
				continue;
			vec3 l = local - palette_object_positions[i];
			palette_object_rotations[i].inverse_rotate(l);
			const float h = l.y();
			if (h > front || h < -behind)
				continue;
			const float hx = 0.02f * palette_object_scales[i][0];
			const float hz = 0.02f * palette_object_scales[i][1];
			if (std::abs(l.x()) > hx + margin || std::abs(l.z()) > hz + margin)
				continue;
			const float depth = std::abs(h);
			const bool on_button = palette_object_pickable[i] &&
				std::abs(l.x()) <= hx + tolerance && std::abs(l.z()) <= hz + tolerance;
			// a hit button always wins over plain tablet surface, otherwise the closest plane wins
			const bool take = on_button
				? (result.object < 0 || depth < best_depth)
				: (result.object < 0 && depth < best_depth);
			if (!take)
				continue;
			best_depth = depth;
			result.on_tablet = true;
			result.object = on_button ? i : -1;
			vec3 c(l.x(), cursor_surface_offset, l.z());
			palette_object_rotations[i].rotate(c);
			result.cursor = palette_object_positions[i] + c;
			vec3 nrm(0.f, 1.f, 0.f);
			palette_object_rotations[i].rotate(nrm);
			result.normal = nrm;
		}
		return result;
	}

	void palette::trigger_function(int id)
	{
		if (object_id_is_valid(id)) {
			picked_object po(*this, id);
			palette_picking_function(po);
		}
	}

	void palette::set_top_toolbar_visibility(const bool visibility)
	{
		if (top_toolbar_visible != visibility) {
			for (int i : top_toolbar_object_group) {
				palette_object_visibility[i] = visibility;
			}
			top_toolbar_visible = visibility;
			palette_changed = true;
		}
	}

	void palette::set_palette_changed()
	{
		palette_changed = true;
	}

	void palette::init_frame(cgv::render::context& ctx)
	{
		palette_text_labels.init_frame(ctx);
	}

	bool palette::object_id_is_valid(const int id) const
	{
		return id >= 0 && id < palette_object_colors.size();
	}

	bool palette::pointcloud_id_is_valid(const int id) const
	{
		return id >= 0 && id < point_cloud_array_managers.size();
	}

	void palette::init(cgv::render::context& ctx)
	{
		ctx_ptr = &ctx;
		
		palette_box_renderer.init(ctx);
		palette_sphere_renderer.init(ctx);
		palette_plane_renderer.init(ctx);
		palette_box_wire_renderer.init(ctx);
		palette_box_plane_renderer.init(ctx);
		palette_icon_renderer.init(ctx);

		palette_spheres.init(ctx);
		palette_boxes.init(ctx);
		palette_planes.init(ctx);
		palette_box_frames.init(ctx);
		palette_box_planes.init(ctx);

		palette_plane_renderer.enable_attribute_array_manager(ctx, palette_planes);
		palette_sphere_renderer.enable_attribute_array_manager(ctx, palette_spheres);
		palette_box_renderer.enable_attribute_array_manager(ctx, palette_boxes);
		palette_box_wire_renderer.enable_attribute_array_manager(ctx, palette_box_frames);
		palette_box_plane_renderer.enable_attribute_array_manager(ctx, palette_box_planes);

		if (!instanced_rendering_prog().is_created()) {
			instanced_rendering_prog().build_program(ctx, "pallete_mesh.glpr", true);
		}
		
		glCreateBuffers(1, &sphere_frame_point_buffer);
		glCreateBuffers(1, &sphere_frame_offset_buffer);
		glCreateBuffers(1, &sphere_frame_color_buffer);
		glGenVertexArrays(1, &sphere_frame_vao);
		{
			auto& prog = instanced_rendering_prog();

			GLuint position_ix = prog.get_position_index();
			GLuint color_ix = prog.get_color_index();
			GLuint offset_ix = prog.get_attribute_location(ctx, "offset");
			
			glBindVertexArray(sphere_frame_vao);
			glEnableVertexAttribArray(position_ix);
			glBindBuffer(GL_ARRAY_BUFFER, sphere_frame_point_buffer);
			glVertexAttribPointer(position_ix, 3, GL_FLOAT, false, 0, nullptr);
			glBindBuffer(GL_ARRAY_BUFFER, 0);

			glEnableVertexAttribArray(color_ix);
			glBindBuffer(GL_ARRAY_BUFFER, sphere_frame_color_buffer);
			glVertexAttribPointer(color_ix, 4, GL_FLOAT, false, 0, nullptr);
			glBindBuffer(GL_ARRAY_BUFFER, 0);
			glVertexAttribDivisor(color_ix, 1);

			glEnableVertexAttribArray(offset_ix);
			glBindBuffer(GL_ARRAY_BUFFER, sphere_frame_offset_buffer);
			glVertexAttribPointer(offset_ix, 4, GL_FLOAT, false, 0, nullptr);
			glBindBuffer(GL_ARRAY_BUFFER, 0);
			glVertexAttribDivisor(offset_ix, 1);
			glBindVertexArray(0);
		}

		cgv::render::ref_point_renderer(ctx, 1);
	}

	void palette::set_buttons_image_file(const std::string& file_name)
	{
		if (palette_button_image_file == file_name)
			return;
		palette_button_image_file = file_name;
		palette_button_texture_needs_upload = true;
	}

	void palette::set_object_uses_button_image(int id, bool use_image)
	{
		if (id < 0 || id >= (int)palette_object_use_button_image.size())
			return;
		palette_object_use_button_image[id] = use_image;
	}

	void palette::set_object_button_image_file(int id, const std::string& file_name)
	{
		if (id < 0 || id >= (int)palette_object_button_image_files.size())
			return;
		if (palette_object_button_image_files[id] == file_name)
			return;
		palette_object_button_image_files[id] = file_name;
		palette_object_button_texture_needs_upload[id] = true;
	}

	void palette::set_object_scale(int id, float scale)
	{
		set_object_scale(id, scale, scale);
	}

	void palette::set_object_scale(int id, float scale_x, float scale_z)
	{
		if (!object_id_is_valid(id))
			return;
		palette_object_scales[id] = cgv::vec2(scale_x, scale_z);
		set_palette_changed();
	}

	void palette::set_object_pickable(int id, bool pickable)
	{
		if (object_id_is_valid(id))
			palette_object_pickable[id] = pickable;
	}

	void palette::set_object_icon_tint(int id, const cgv::rgba& tint)
	{
		if (id < 0 || id >= (int)palette_object_icon_tints.size())
			return;
		if (palette_object_icon_tints[id] == tint)
			return;
		palette_object_icon_tints[id] = tint;
		set_palette_changed();
	}

	cgv::rgba& palette::object_color(const int id)
	{
		return palette_object_colors[id];
	}

	const cgv::vec3& palette::object_position(const int id) const
	{
		static const cgv::vec3 invalid_position(0.f);
		if (!object_id_is_valid(id))
			return invalid_position;
		return palette_object_positions[id];
	}

	void palette::set_object_position(const int id, const cgv::vec3& position)
	{
		if (!object_id_is_valid(id))
			return;
		palette_object_positions[id] = position;
		place_object_label(id);
		set_palette_changed();
	}

	void palette::set_object_placement(const int id, const cgv::vec3& position, const cgv::quat& rotation)
	{
		if (!object_id_is_valid(id))
			return;
		palette_object_positions[id] = position;
		palette_object_rotations[id] = rotation;
		place_object_label(id);
		set_palette_changed();
	}

	void palette::set_object_panel(const int id, const int panel)
	{
		if (!object_id_is_valid(id) || panel < 0 || panel >= max_panels)
			return;
		palette_object_panel[id] = panel;
		set_palette_changed();
	}

	void palette::set_panel_visible(const int panel, const bool visible)
	{
		if (panel < 0 || panel >= max_panels || palette_panel_visible[panel] == visible)
			return;
		palette_panel_visible[panel] = visible;
		// text labels are not covered by the render index rebuild, so drive them directly
		for (size_t id = 0; id < palette_object_panel.size(); ++id) {
			if (palette_object_panel[id] == panel)
				refresh_object_label_visibility((int)id);
		}
		set_palette_changed();
	}

	bool palette::is_panel_visible(const int panel) const
	{
		if (panel < 0 || panel >= max_panels)
			return false;
		return palette_panel_visible[panel];
	}

	bool palette::object_is_visible(const int id) const
	{
		if (!object_id_is_valid(id))
			return false;
		return palette_object_visibility[id] && palette_panel_visible[palette_object_panel[id]];
	}

	cgv::render::point_render_style& palette::point_style()
	{
		return point_cloud_style;
	}

	cgv::render::sphere_render_style& palette::sphere_style()
	{
		return p_sphere_style;
	}

	cgv::render::box_render_style& palette::box_style()
	{
		return p_box_style;
	}

	cgv::render::box_render_style& palette::plane_style()
	{
		return p_plane_style;
	}

	cgv::render::box_wire_render_style& palette::wire_box_style()
	{
		return p_box_wire_style;
	}

	cgv::render::box_render_style& palette::box_plane_style()
	{
		return p_box_plane_style;
	}

	void palette::clear(cgv::render::context& ctx)
	{
		palette_box_renderer.clear(ctx);
		palette_sphere_renderer.clear(ctx);
		palette_plane_renderer.clear(ctx);
		palette_box_wire_renderer.clear(ctx);
		palette_box_plane_renderer.clear(ctx);
		palette_icon_renderer.clear(ctx);
		if (palette_button_texture.is_created())
			palette_button_texture.destruct(ctx);
		for (auto& tex : palette_object_button_textures) {
			if (tex.is_created())
				tex.destruct(ctx);
		}

		glDeleteBuffers(1, &sphere_frame_point_buffer);
		glDeleteBuffers(1, &sphere_frame_offset_buffer);
		glDeleteBuffers(1, &sphere_frame_color_buffer);
		glDeleteVertexArrays(1, &sphere_frame_vao);
		
		cgv::render::ref_point_renderer(ctx, -1);

		for (auto& m : point_cloud_array_managers) {
			m.destruct(ctx);
		}
	}


	void palette::init_text_labels(cgv::render::context& ctx, vr_view_interactor* vr_view_ptr)
	{
		palette_text_labels.set_vr_view(vr_view_ptr);
		palette_text_labels.init(ctx);
	}


	void palette::set_colors(const std::vector<cgv::rgba>& palette_colors)
	{
		palette_changed = true;

		//update colors
		for (int i = 0; i < palette_colors.size(); i++)
			palette_object_colors[i] = palette_colors[i];
	}

	//text labels

	void palette::place_object_label(unsigned int obj_ix)
	{
		if (obj_ix >= palette_text_label_ids.size())
			return;
		const int li = palette_text_label_ids[obj_ix];
		if (li < 0)
			return;

		//original = 0.05
		static double constexpr step_width = 0.10;
		const float label_scale = obj_ix < palette_object_label_scales.size() ? palette_object_label_scales[obj_ix] : 0.2f;

		const cgv::quat& extra_rotation = palette_object_rotations[obj_ix];

		// lift the label off its object, rotated the same way the object itself is rotated
		vec3 offset(0.0f, (float)(0.7071068 * 0.5 * step_width), (float)(0.7071068 * 0.5 * step_width));
		extra_rotation.rotate(offset);

		const vec3 position = palette_object_positions[obj_ix] + offset;
		const cgv::quat orientation = extra_rotation * label_base_orientation;

		palette_text_labels.place_label(li, position, orientation, label_coord_system, LA_CENTER, label_scale);
	}

	void palette::set_label_coordinate_system(CoordinateSystem coord_system)
	{
		label_coord_system = coord_system;
		refresh_label_placement();
	}

	void palette::refresh_label_placement()
	{
		for (unsigned i = 0; i < palette_text_label_ids.size(); ++i)
			place_object_label(i);
	}

	void palette::set_label_text(unsigned int obj_ix, std::string txt)
	{
		auto& li = palette_text_label_ids[obj_ix];
		if (li == -1) {
			li = palette_text_labels.add_label(txt, cgv::rgba(0.5, 0.5, 0.5, 0.75));
		}
		else {
			// update_label_text skips the rebuild when the text is unchanged; place_object_label
			// below restores the placement that set_label would have reset anyway
			palette_text_labels.update_label_text(li, txt);
		}

		place_object_label(obj_ix);
		// never unconditionally show: the object or its whole panel may be hidden
		refresh_object_label_visibility((int)obj_ix);
	}

	void palette::set_object_label_scale(int id, float scale)
	{
		if (id < 0 || id >= (int)palette_object_label_scales.size())
			return;
		palette_object_label_scales[id] = scale;
		place_object_label(id);
	}

	void palette::set_object_label_color(int id, const cgv::rgba& color)
	{
		if (id < 0 || id >= (int)palette_text_label_ids.size() || palette_text_label_ids[id] < 0)
			return;
		const int li = palette_text_label_ids[id];
		const std::string text = palette_text_labels.get_label_text(li);
		palette_text_labels.set_label(li, text, color);
		place_object_label(id);
		refresh_object_label_visibility(id);
	}

	const std::string& palette::get_label_text(unsigned obj_ix)
	{
		return this->palette_text_labels.get_label_text(palette_text_label_ids[obj_ix]);
	}

	void palette::set_object_data(const int id, void* data_ptr)
	{
		palette_object_data[id] = data_ptr;
	}

	void palette::render_palette(cgv::render::context& ctx, const cgv::mat34& pose) {
		static const quat object_tilt = quat(vec3(0, 0, 1), cgv::math::deg2rad(-37.5f));
		static const quat icon_rotation = quat(vec3(1, 0, 0), cgv::math::deg2rad(-90.0f));
		static const vec3 icon_offset(0.0f, 0.008f, 0.0f);

		

		auto shape_to_index = [](const selection_shape& shape) {return (unsigned)shape - 1; };

		palette_text_labels.draw(ctx);

		if (palette_changed) {
			palette_indices.clear();
			palette_indices.resize(NUM_PALETTE_OBJECTS);
			for (int i = 0; i < palette_object_shapes.size(); ++i) {
				if (object_is_visible(i))
					palette_indices[palette_object_shapes[i]].push_back(i);
			}
		}

		auto& sphere_indices = palette_indices[PO_SPHERE];
		auto& box_indices = palette_indices[PO_CUBOID];
		auto& plane_indices = palette_indices[PO_PLANE];
		auto& box_wire_indices = palette_indices[PO_BOX_FRAME];
		auto& sphere_frame_indices = palette_indices[PO_SPHERE_FRAME];
		auto& box_plane_indices = palette_indices[PO_BOX_PLANE];
		auto& cone_indices = palette_indices[PO_CONE];
		auto& cylinder_indices = palette_indices[PO_CYLINDER];

		if (palette_changed) {
			//palette_changed = false;
			//std::cout << "sphere_indices: " << sphere_indices.size() << std::endl;
			if (sphere_indices.size() > 0) {
				palette_sphere_renderer.set_render_style(p_sphere_style);
				palette_sphere_renderer.set_position_array(ctx, palette_object_positions);
				palette_sphere_renderer.set_color_array(ctx, palette_object_colors);
				palette_sphere_renderer.set_indices(ctx, sphere_indices);
			}
			//std::cout << "box_indices: " << box_indices.size() << std::endl;
			// combine the shared tilt with the per object rotation so objects can sit on panels
			// that are turned relative to the palette pose
			std::vector<quat> rotations(palette_object_shapes.size(), object_tilt);
			for (size_t oi = 0; oi < rotations.size(); ++oi)
				rotations[oi] = palette_object_rotations[oi] * object_tilt;			if (box_indices.size() > 0) {
				palette_box_renderer.set_render_style(p_box_style);
				palette_box_renderer.set_position_array(ctx, palette_object_positions);
				palette_box_renderer.set_rotation_array(ctx, rotations);
				palette_box_renderer.set_color_array(ctx, palette_object_colors);
				palette_box_renderer.set_indices(ctx, box_indices);
			}

			//std::cout << "plane_indices: " << plane_indices.size() << std::endl;
			p_plane_style.default_extent = vec3(0.04, 0.005, 0.04);
			if (plane_indices.size() > 0) {
				palette_plane_renderer.set_render_style(p_plane_style);
				palette_plane_renderer.set_position_array(ctx, palette_object_positions);
				palette_plane_renderer.set_rotation_array(ctx, rotations);
				palette_plane_renderer.set_color_array(ctx, palette_object_colors);
				palette_plane_renderer.set_indices(ctx, plane_indices);
			}
			//std::cout << "box_wire_indices: " << box_wire_indices.size() << std::endl;
			if (box_wire_indices.size() > 0) {
				palette_box_wire_renderer.set_render_style(p_box_wire_style);
				palette_box_wire_renderer.set_position_array(ctx, palette_object_positions);
				palette_box_wire_renderer.set_rotation_array(ctx, rotations);
				palette_box_wire_renderer.set_color_array(ctx, palette_object_colors);
				palette_box_wire_renderer.set_indices(ctx, box_wire_indices);
			}

			if (sphere_frame_indices.size() > 0) {
				
				//auto& points = icosahedron_points();

				// the tessellation only depends on the constant subdivision level, so compute it once
				if (sphere_points.empty())
					tesselate_geodesic_sphere(1, sphere_points, sphere_triangles);

				GLuint point_buffer = sphere_frame_point_buffer;
				GLuint offset_buffer = sphere_frame_offset_buffer;
				GLuint color_buffer = sphere_frame_color_buffer;
				
				std::vector<cgv::vec4> offsets;
				std::vector<cgv::rgba> colors;

				for (auto& sfi : sphere_frame_indices) {
					offsets.emplace_back(palette_object_positions[sfi], 1.f);
					colors.emplace_back(palette_object_colors[sfi]);
				}

				auto& prog = instanced_rendering_prog();

				glNamedBufferData(point_buffer, sphere_points.size() * sizeof(vec3), sphere_points.data(), GL_STATIC_DRAW);
				glNamedBufferData(offset_buffer, offsets.size() * sizeof(cgv::vec4), offsets.data(), GL_STATIC_DRAW);
				glNamedBufferData(color_buffer, colors.size() * sizeof(cgv::rgba), colors.data(), GL_STATIC_DRAW);
			}

			// render rounding corner box renderer for palette
			p_box_plane_style.rounding = true;
			p_box_plane_style.default_extent = vec3(0.04, 0.01, 0.04);
			p_box_plane_style.default_radius = 0.0075f;
			//std::cout << "box_plane_indices: " << box_plane_indices.size() << std::endl;
			if (box_plane_indices.size() > 0) {
				palette_box_plane_renderer.set_render_style(p_box_plane_style);
				palette_box_plane_renderer.set_position_array(ctx, palette_object_positions);
				// these buttons are flat slabs whose thin axis is the local y axis. Without a
				// rotation they always lie flat in the palette pose, which only looks right for a
				// horizontal tray; the per object rotation stands them up on the floating panels.
				palette_box_plane_renderer.set_rotation_array(ctx, palette_object_rotations);
				palette_box_plane_renderer.set_color_array(ctx, palette_object_colors);
				std::vector<vec3> extents(palette_object_scales.size());
				for (size_t oi = 0; oi < extents.size(); ++oi)
					extents[oi] = vec3(0.04f * palette_object_scales[oi][0], 0.01f, 0.04f * palette_object_scales[oi][1]);
				palette_box_plane_renderer.set_extent_array(ctx, extents);
				palette_box_plane_renderer.set_indices(ctx, box_plane_indices);
			}
		}
		ctx.push_modelview_matrix();
		auto transform = cgv::math::identity4<double>();
		for (int i = 0; i < 3; ++i)
			transform.set_row(i, pose.row(i));
		ctx.set_modelview_matrix(ctx.get_modelview_matrix() * transform);

		if (palette_button_texture_needs_upload && !palette_button_image_file.empty()) {
			if (palette_button_texture.is_created())
				palette_button_texture.destruct(ctx);
			palette_button_texture = cgv::render::texture("uint8[R,G,B,A]");
			palette_button_texture.set_min_filter(cgv::render::TF_LINEAR);
			palette_button_texture.set_mag_filter(cgv::render::TF_LINEAR);
			if (!palette_button_texture.create_from_image(ctx, palette_button_image_file)) {
				std::cerr << "[palette] Failed to load button image: " << palette_button_image_file << "\n";
				palette_button_texture.destruct(ctx);
			}
			palette_button_texture_needs_upload = false;
		}

		if (box_indices.size())
			palette_box_renderer.render(ctx, 0, box_indices.size());

		if (box_wire_indices.size())
			palette_box_wire_renderer.render(ctx, 0, box_wire_indices.size());

		if (sphere_indices.size())
			palette_sphere_renderer.render(ctx, 0, sphere_indices.size());
		if (plane_indices.size())
			palette_plane_renderer.render(ctx, 0, plane_indices.size());

		if (box_plane_indices.size())
			palette_box_plane_renderer.render(ctx, 0, box_plane_indices.size());

		// Collect the icons first and group them by texture. Every texture switch needs its own
		// draw call, but all buttons that share an image can be drawn at once, which removes the
		// four single element attribute uploads that each button used to issue on its own.
		icon_draw_list.clear();
		for (int i = 0; i < (int)palette_object_positions.size(); ++i) {
			if (!object_is_visible(i))
				continue;
			if (i >= (int)palette_object_use_button_image.size() || !palette_object_use_button_image[i])
				continue;

			const bool has_specific_file = i < (int)palette_object_button_image_files.size() && !palette_object_button_image_files[i].empty();
			cgv::render::texture* tex_ptr = nullptr;

			if (has_specific_file) {
				auto& tex = palette_object_button_textures[i];
				if ((int)palette_object_button_texture_needs_upload.size() <= i)
					continue;
				if (palette_object_button_texture_needs_upload[i] || !tex.is_created()) {
					if (tex.is_created())
						tex.destruct(ctx);
					tex = cgv::render::texture("uint8[R,G,B,A]");
					tex.set_min_filter(cgv::render::TF_LINEAR);
					tex.set_mag_filter(cgv::render::TF_LINEAR);
					if (!tex.create_from_image(ctx, palette_object_button_image_files[i])) {
						std::cerr << "[palette] Failed to load button image: " << palette_object_button_image_files[i] << "\n";
						if (tex.is_created())
							tex.destruct(ctx);
					}
					palette_object_button_texture_needs_upload[i] = false;
				}
				if (tex.is_created())
					tex_ptr = &tex;
			}
			else if (palette_button_texture.is_created()) {
				tex_ptr = &palette_button_texture;
			}

			if (!tex_ptr)
				continue;

			// the icon sits slightly in front of its button, along the buttons own up direction
			vec3 offset = icon_offset;
			palette_object_rotations[i].rotate(offset);
			icon_draw_list.push_back({ tex_ptr,
				palette_object_positions[i] + offset,
				palette_object_rotations[i] * icon_rotation,
				i < (int)palette_object_icon_tints.size() ? palette_object_icon_tints[i] : cgv::rgba(1.0f, 1.0f, 1.0f, 1.0f),
				palette_object_scales[i] });
		}

		if (!icon_draw_list.empty()) {
			std::stable_sort(icon_draw_list.begin(), icon_draw_list.end(),
				[](const icon_draw_entry& a, const icon_draw_entry& b) {
					return a.tex < b.tex;
				});

			static const cgv::math::fvec<float, 2> icon_extent(0.030f, 0.030f);
			static const cgv::math::fvec<float, 4> icon_texcoord(0.0f, 0.0f, 1.0f, 1.0f);
			palette_icon_renderer.set_render_style(p_icon_style);

			size_t begin = 0;
			while (begin < icon_draw_list.size()) {
				size_t end = begin + 1;
				while (end < icon_draw_list.size() && icon_draw_list[end].tex == icon_draw_list[begin].tex)
					++end;

				const size_t count = end - begin;
				icon_batch_positions.clear();
				icon_batch_rotations.clear();
				icon_batch_colors.clear();
				icon_batch_extents.clear();
				for (size_t k = begin; k < end; ++k) {
					icon_batch_positions.push_back(icon_draw_list[k].position);
					icon_batch_rotations.push_back(icon_draw_list[k].rotation);
					icon_batch_colors.push_back(icon_draw_list[k].tint);
					const cgv::vec2& s = icon_draw_list[k].scale;
					cgv::math::fvec<float, 2> extent(icon_extent[0] * s[0], icon_extent[1] * s[1]);
					// non square slots: fit the image into the slot without distorting it
					const cgv::render::texture* t = icon_draw_list[k].tex;
					if (s[0] != s[1] && t->get_width() > 0 && t->get_height() > 0) {
						const float image_aspect = (float)t->get_width() / (float)t->get_height();
						if (extent[0] / extent[1] > image_aspect)
							extent[0] = extent[1] * image_aspect;
						else
							extent[1] = extent[0] / image_aspect;
					}
					icon_batch_extents.push_back(extent);
				}
				icon_batch_texcoords.assign(count, icon_texcoord);

				cgv::render::texture* tex_ptr = icon_draw_list[begin].tex;
				tex_ptr->enable(ctx, 0);
				palette_icon_renderer.set_position_array(ctx, icon_batch_positions);
				palette_icon_renderer.set_rotation_array(ctx, icon_batch_rotations);
				palette_icon_renderer.set_color_array(ctx, icon_batch_colors);
				palette_icon_renderer.set_extent_array(ctx, icon_batch_extents);
				palette_icon_renderer.set_texcoord_array(ctx, icon_batch_texcoords);
				palette_icon_renderer.render(ctx, 0, count);
				tex_ptr->disable(ctx);

				begin = end;
			}
		}

		// Render cone icons on the palette toolbar
		if (cone_indices.size() > 0) {
			auto& cr = cgv::render::ref_cone_renderer(ctx);
			cgv::render::cone_render_style crs;
			cr.set_render_style(crs);
			float icon_size = 0.018f;
			cone_scratch_positions.clear();
			cone_scratch_radii.clear();
			cone_scratch_colors.clear();
			for (auto& ci : cone_indices) {
				vec3 axis(0.f, icon_size * 2.0f, 0.f);
				palette_object_rotations[ci].rotate(axis);
				vec3 base = palette_object_positions[ci];
				vec3 tip = base + axis;
				cone_scratch_positions.push_back(base);
				cone_scratch_positions.push_back(tip);
				cone_scratch_radii.push_back(icon_size * 0.5f);
				cone_scratch_radii.push_back(0.0f);
				cone_scratch_colors.push_back(palette_object_colors[ci]);
				cone_scratch_colors.push_back(palette_object_colors[ci]);
			}
			cr.set_position_array(ctx, cone_scratch_positions);
			cr.set_radius_array(ctx, cone_scratch_radii);
			cr.set_color_array(ctx, cone_scratch_colors);
			cr.render(ctx, 0, cone_scratch_positions.size());
		}

		// Render cylinder icons on the palette toolbar
		if (cylinder_indices.size() > 0) {
			auto& cr = cgv::render::ref_cone_renderer(ctx);
			cgv::render::cone_render_style crs;
			cr.set_render_style(crs);
			float icon_size = 0.018f;
			cone_scratch_positions.clear();
			cone_scratch_radii.clear();
			cone_scratch_colors.clear();
			for (auto& ci : cylinder_indices) {
				vec3 axis(icon_size, 0.f, 0.f);
				palette_object_rotations[ci].rotate(axis);
				vec3 center = palette_object_positions[ci];
				vec3 left = center - axis;
				vec3 right = center + axis;
				cone_scratch_positions.push_back(left);
				cone_scratch_positions.push_back(right);
				cone_scratch_radii.push_back(icon_size * 0.5f);
				cone_scratch_radii.push_back(icon_size * 0.5f);
				cone_scratch_colors.push_back(palette_object_colors[ci]);
				cone_scratch_colors.push_back(palette_object_colors[ci]);
			}
			cr.set_position_array(ctx, cone_scratch_positions);
			cr.set_radius_array(ctx, cone_scratch_radii);
			cr.set_color_array(ctx, cone_scratch_colors);
			cr.render(ctx, 0, cone_scratch_positions.size());
		}

		if (sphere_frame_indices.size() > 0) {
			auto& prog = instanced_rendering_prog();
			prog.set_uniform(ctx, "model_matrix", cgv::math::scale4(icosahedron_scale, icosahedron_scale, icosahedron_scale));

			//auto& indices = icosahedron_triangles();
			
			prog.enable(ctx);
			glBindVertexArray(sphere_frame_vao);
			glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
			glDrawElementsInstanced(GL_TRIANGLES, sphere_triangles.size(), GL_UNSIGNED_INT, sphere_triangles.data(), (GLsizei)sphere_frame_indices.size());
			glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
			glBindVertexArray(0);
			prog.disable(ctx);

			//ctx.draw_edges_of_faces(&points[0][0], nullptr, nullptr, indices.data(), nullptr, nullptr, 20, 3);
			//ctx.ref_default_shader_program().disable(ctx);

		}

		auto model_view = ctx.get_modelview_matrix();
		ctx.push_modelview_matrix();
		for (int i = 0; i < point_clouds_point_positions.size();++i) {
			cgv::dmat4 model = cgv::math::translate4<float>(point_cloud_positions[i]) * cgv::math::scale4(vec3(point_cloud_scales[i])); //TODO add rotation
			ctx.set_modelview_matrix(model_view * model);
			auto& pr = cgv::render::ref_point_renderer(ctx);
			if (point_clouds_point_positions[i].size() == 0)
				continue;
			if (!point_cloud_array_managers[i].is_created())
				point_cloud_array_managers[i].init(*ctx_ptr);
			pr.set_render_style(point_cloud_style);
			if (palette_changed) {
				pr.enable_attribute_array_manager(ctx, point_cloud_array_managers[i]);
				pr.set_position_array(ctx, point_clouds_point_positions[i]);
				pr.set_color_array(ctx, point_clouds_point_colors[i]);
				pr.render(ctx, 0, point_clouds_point_positions[i].size());
			}
			else {
				pr.enable_attribute_array_manager(ctx, point_cloud_array_managers[i]);
				pr.render(ctx, 0, point_clouds_point_positions[i].size());
			}
			pr.disable_attribute_array_manager(ctx, point_cloud_array_managers[i]);
		}
		ctx.pop_modelview_matrix();

		ctx.pop_modelview_matrix();
		palette_changed = false;
	}

	void palette::generate_preview(point_cloud& points, std::vector<vec3>& point_positions, std::vector<cgv::rgb8>& point_colors, int detail_level)
	{
		static cgv::pointcloud::octree_lod_generator<cgv::pointcloud::SimpleLODPoint> lod_generator;

		std::vector<cgv::pointcloud::SimpleLODPoint> scaled_points(points.get_nr_points());
		points.create_colors(); // create colors if not already existing

		//create a scaled copy
		cgv::dvec3 centroid(0);
		box3 bounds;
		int nr_points = points.get_nr_points();
		for (int i = 0; i < nr_points; ++i) {
			vec3& p = points.pnt(i);
			centroid += p;
			bounds.add_point(p);
		}
		centroid /= (double)nr_points;
		int max_ix = bounds.get_max_extent_coord_index();
		const float phi = (1.0 + sqrt(5.0)) / 2.0;
		float scale = (phi * palette::icosahedron_scale) / (0.5f * (bounds.get_max_pnt()[max_ix] - bounds.get_min_pnt()[max_ix]));
		for (int i = 0; i < nr_points; ++i) {
			vec3& p = points.pnt(i);
			scaled_points[i].position() = scale * (p - centroid);
			scaled_points[i].color() = points.clr(i);
		}
		//generate lod points
		std::vector<cgv::pointcloud::SimpleLODPoint> preview_lod_points;
		preview_lod_points = lod_generator.generate_lods(scaled_points);

		//get rid of higher level points for preview in palette
		for (int i = 0; i < preview_lod_points.size(); ++i) {
			cgv::pointcloud::SimpleLODPoint& p = preview_lod_points[i];
			if (p.level() <= detail_level) {
				point_colors.push_back(p.color());
				point_positions.push_back(p.position());
			}
		}
	}



	picked_object::picked_object(palette& p, int id)
	{
		palette_ptr = &p;
		id_p = id;
	}

	void* picked_object::data()
	{
		return palette_ptr->palette_object_data[id()];
	}
	int picked_object::position_in_group()
	{
		return palette_ptr->positions_in_group[id()];
	}
	int picked_object::id()
	{
		return id_p;
	}
	PaletteObjectGroup picked_object::object_group()
	{
		return palette_ptr->palette_object_groups[id()];
	}
	PaletteObject picked_object::object_type()
	{
		return palette_ptr->palette_object_shapes[id()];
	}
	palette* picked_object::get_palette_ptr()
	{
		return this->palette_ptr;
	}
}



#include <cgv/gui/provider.h>

namespace cgv {
	namespace gui {

		struct palette_gui_creator : public gui_creator {
			/// attempt to create a gui and return whether this was successful
			bool create(provider* p, const std::string& label,
				void* value_ptr, const std::string& value_type,
				const std::string& gui_type, const std::string& options, bool*) {
				if (value_type != cgv::type::info::type_name<vrui::palette>::get_name())
					return false;
				vrui::palette* s_ptr = reinterpret_cast<vrui::palette*>(value_ptr);
				cgv::base::base* b = dynamic_cast<cgv::base::base*>(p);
				if (p->begin_tree_node("point cloud style", s_ptr->point_style(), false)) {
					p->align("\a");
					p->add_gui("point cloud style", s_ptr->point_style());
					p->align("\b");
				}
				if (p->begin_tree_node("sphere style", s_ptr->sphere_style(), false)) {
					p->align("\a");
					p->add_gui("sphere style", s_ptr->sphere_style());
					p->align("\b");
				}
				if (p->begin_tree_node("box style", s_ptr->box_style(), false)) {
					p->align("\a");
					p->add_gui("box style", s_ptr->box_style());
					p->align("\b");
				}
				if (p->begin_tree_node("plane style", s_ptr->plane_style(), false)) {
					p->align("\a");
					p->add_gui("plane style", s_ptr->plane_style());
					p->align("\b");
				}
				if (p->begin_tree_node("wire box style", s_ptr->wire_box_style(), false)) {
					p->align("\a");
					p->add_gui("wire box style", s_ptr->wire_box_style());
					p->align("\b");
				}
				//p->add_member_control(b, "CLOD factor", s_ptr->CLOD, "value_slider", "min=0.1;max=10;ticks=true");
				return true;
			}
		};

		cgv::gui::gui_creator_registration<palette_gui_creator> pgc("palette_gui_creator");
	}
}