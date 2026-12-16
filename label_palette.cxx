#include "label_palette.h"

namespace vrui {
	label_palette::label_palette()
	{
		mode_button_ids.fill(-1);
	}

	void label_palette::build(const std::vector<cgv::rgba>& PALETTE_COLOR_MAPPING, int width, int height, const PaletteObject shape)
	{
		sphere_style().radius = 0.02f;
		box_style().default_extent = cgv::vec3(0.04, 0.04, 0.04);
		wire_box_style().default_extent = cgv::vec3(0.04, 0.04, 0.04);
		box_plane_style().default_extent = cgv::vec3(0.04, 0.04, 0.04);

		// 25 positions for labels = 0.05
		static double constexpr step_width = 0.10;

		// sphere grid (main semantic palette)
		uintptr_t num_center_spheres = 0;
		int col_i = 0;
		int off = width / 2;
		for (int iz = height; iz > 0; iz--) {
			for (int ix = -off; ix < width-off; ix++) {
				int id = this->add_object(
					shape,
					cgv::vec3(ix * step_width, 0.1, -iz * step_width),
					PALETTE_COLOR_MAPPING[col_i++]);
			}
		}

		// Right-side shortcut buttons (12 total, position_in_group 0-11 within POG_LEFT_TOOLBAR)
		static const cgv::rgba placeholder_color(0.0f, 0.0f, 0.0f, 0.5f);
		const int first_placeholder_x = off + 1; // immediately to the right of the main grid
		int sp = 0; // shortcut position counter, fills shortcut_ids in build order

		// Row 1 (pos 0-1): paint-mode +SIZE / -SIZE (labels set dynamically by update_interaction_mode)
		for (int c = 0; c < 2; ++c)
			shortcut_ids[sp++] = this->add_object(shape, cgv::vec3((first_placeholder_x + c) * step_width, 0.1, -6 * step_width), placeholder_color, PaletteObjectGroup::POG_LEFT_TOOLBAR);

		// Row 2 (pos 2-3): paint-mode IN / OUT (labels set dynamically by update_interaction_mode)
		for (int c = 0; c < 2; ++c)
			shortcut_ids[sp++] = this->add_object(shape, cgv::vec3((first_placeholder_x + c) * step_width, 0.1, -5 * step_width), placeholder_color, PaletteObjectGroup::POG_LEFT_TOOLBAR);

		// Row 3 (pos 4): single centered UNDO button
		{
			int id = this->add_object(shape, cgv::vec3((first_placeholder_x + 0.5) * step_width, 0.1, -4 * step_width), placeholder_color, PaletteObjectGroup::POG_LEFT_TOOLBAR);
			set_label_text(id, "UNDO");
			shortcut_ids[sp++] = id;
		}

		// Row 4 (pos 5-6): SEM view / INST view
		{
			int id = this->add_object(shape, cgv::vec3(first_placeholder_x * step_width, 0.1, -3 * step_width), placeholder_color, PaletteObjectGroup::POG_LEFT_TOOLBAR);
			set_label_text(id, "SEM");
			shortcut_ids[sp++] = id;
			id = this->add_object(shape, cgv::vec3((first_placeholder_x + 1) * step_width, 0.1, -3 * step_width), placeholder_color, PaletteObjectGroup::POG_LEFT_TOOLBAR);
			set_label_text(id, "INST");
			shortcut_ids[sp++] = id;
		}

		// Row 5 (pos 7-9): +COUNT / instance display / -COUNT
		{
			int id = this->add_object(shape, cgv::vec3(first_placeholder_x * step_width, 0.1, -2 * step_width), placeholder_color, PaletteObjectGroup::POG_LEFT_TOOLBAR);
			set_label_text(id, "+CNT");
			shortcut_ids[sp++] = id;
			id = this->add_object(shape, cgv::vec3((first_placeholder_x + 0.5) * step_width, 0.1, -2 * step_width), placeholder_color, PaletteObjectGroup::POG_LEFT_TOOLBAR);
			set_label_text(id, "1"); // updated at runtime with current instance counter
			instance_display_button_id = id;
			shortcut_ids[sp++] = id;
			id = this->add_object(shape, cgv::vec3((first_placeholder_x + 1) * step_width, 0.1, -2 * step_width), placeholder_color, PaletteObjectGroup::POG_LEFT_TOOLBAR);
			set_label_text(id, "-CNT");
			shortcut_ids[sp++] = id;
		}

		// Row 6 (pos 10-11): placeholders (empty/unused in all modes)
		for (int c = 0; c < 2; ++c)
			shortcut_ids[sp++] = this->add_object(shape, cgv::vec3((first_placeholder_x + c) * step_width, 0.1, -1 * step_width), placeholder_color, PaletteObjectGroup::POG_LEFT_TOOLBAR);

		// Row 1 center (pos 12): CP mode param-cycle toggle (hidden by default, shown only in LABELING_3)
		{
			int id = this->add_object(shape, cgv::vec3((first_placeholder_x + 0.5) * step_width, 0.1, -6 * step_width), placeholder_color, PaletteObjectGroup::POG_LEFT_TOOLBAR);
			shortcut_ids[12] = id;
			this->set_object_visibility(id, false);
		}

		// Panel toggles (pos 13-15): shown on their own small panel. Left switches the colour
		// panel, middle locks both side panels in place, right switches the function button panel.
		for (int c = 0; c < 3; ++c) {
			toggle_ids[c] = this->add_object(shape,
				cgv::vec3((first_placeholder_x + c) * step_width, 0.1, 1 * step_width),
				placeholder_color, PaletteObjectGroup::POG_LEFT_TOOLBAR);
		}
		// Pos 16: one row further up (smaller z maps to higher on the upright panel), switches
		// between the hand mounted palette and the floating panels.
		toggle_ids[3] = this->add_object(shape,
			cgv::vec3((first_placeholder_x + 1) * step_width, 0.1, 0 * step_width),
			placeholder_color, PaletteObjectGroup::POG_LEFT_TOOLBAR);
		// Pos 17: top row left of the hand/floating button, shows the active interaction mode
		// (clicking it opens the mode dropup)
		// raised by the half size difference to its 1.25 scale so its lower edge lines up with the row
		mode_indicator_id = this->add_object(shape,
			cgv::vec3(first_placeholder_x * step_width, 0.1, -0.015), placeholder_color);
		set_object_scale(mode_indicator_id, 1.25f);

		// dropup entries stacked above the indicator, hidden until the dropup is opened
		for (int k = 0; k < num_mode_options; ++k) {
			mode_option_ids[k] = this->add_object(shape,
				cgv::vec3(first_placeholder_x * step_width, 0.1, -(1 + k) * step_width), placeholder_color);
			set_object_scale(mode_option_ids[k], 1.25f);
			set_object_visibility(mode_option_ids[k], false);
		}

		// Pos 18, top row right of the hand/floating button: allow / forbid painting over labeled points
		toggle_ids[4] = this->add_object(shape,
			cgv::vec3((first_placeholder_x + 2) * step_width, 0.1, 0 * step_width),
			placeholder_color, PaletteObjectGroup::POG_LEFT_TOOLBAR);
		// Pos 19, top row between the mode image and the overpaint toggle: show/hide controller tips
		toggle_ids[5] = this->add_object(shape,
			cgv::vec3((first_placeholder_x + 1) * step_width, 0.1, -1 * step_width),
			placeholder_color, PaletteObjectGroup::POG_LEFT_TOOLBAR);
		set_object_scale(toggle_ids[5], 0.75f);

		// display only equation of the control point mode, in the slot of the brush shape toolbar
		// (unused in that mode) and as wide as the whole toolbar
		cp_equation_id = this->add_object(shape,
			cgv::vec3(0.0, 0.1, -6 * step_width - 0.013), placeholder_color);
		set_object_scale(cp_equation_id, 11.0f, 2.0f);
		set_object_pickable(cp_equation_id, false);
		set_object_visibility(cp_equation_id, false);

		// Mode menus of TELEPORT and CONFIG. They share the tray coordinates of the labeling
		// panels (left: centred where the colour grid is, right: the function button columns)
		// and are shown/hidden per interaction mode through their own panels.
		{
			auto add_mode_button = [&](int b, double x, double z, const char* text) {
				int id = this->add_object(shape, cgv::vec3(x * step_width, 0.1, z * step_width),
					placeholder_color);
				set_label_text(id, text);
				mode_button_ids[b] = id;
			};
			const double fx = first_placeholder_x;

			// TELEPORT, left controller shortcuts
			// Rows use the lowest tray rows (-1 is the bottom row of the labeling panels).
			add_mode_button(MB_TP_INSTANT,    -0.5, -3, "INSTANT");  // state pair with SET PT
			add_mode_button(MB_TP_SET_POINT,   0.5, -3, "SET PT");
			add_mode_button(MB_TP_NEXT_SP,    -0.5, -2, "+SP");
			add_mode_button(MB_TP_GOTO_SP,     0.0, -2, "0/0");      // label shows the selected set point
			add_mode_button(MB_TP_PREV_SP,     0.5, -2, "-SP");
			add_mode_button(MB_TP_CLEAR_SP,    0.0, -1, "CLR SP");

			// TELEPORT, right controller shortcuts
			add_mode_button(MB_TP_BG_UP,    fx,       -2, "+BG");
			add_mode_button(MB_TP_BG_DOWN,  fx + 1,   -2, "-BG");
			add_mode_button(MB_TP_TABLE,    fx + 0.5, -1, "TABLE");

			// CONFIG, left controller shortcuts
			add_mode_button(MB_CFG_SIZE_UP,   -0.5, -1, "+PT");
			add_mode_button(MB_CFG_SIZE_DOWN,  0.5, -1, "-PT");

			// CONFIG, right controller shortcuts
			add_mode_button(MB_CFG_VALUE_UP,   fx,       -3, "+CLOD"); // relabelled +RAD/-RAD with the probe
			add_mode_button(MB_CFG_VALUE_DOWN, fx + 1,   -3, "-CLOD");
			add_mode_button(MB_CFG_CLOD_TOOL,  fx,       -2, "CLOD");  // state pair with PROBE
			add_mode_button(MB_CFG_PROBE_TOOL, fx + 1,   -2, "PROBE");
			add_mode_button(MB_CFG_APPLY,      fx + 0.5, -1, "APPLY");
		}

		set_top_toolbar_visibility(true);

		// text for palette
		set_label_text(0, "delete");
		set_label_text(1, "clear label");
	
		set_palette_changed();
	}


}