#pragma once
#include "palette.h"
#include <vector>
#include <array>


namespace vrui {

	class label_palette : public palette {

	public:
		label_palette();

		/**
			builds a grid of spheres with the ids 0 to width*height-1
			@param PALETTE_COLOR_MAPPING : sphere colors
		*/
		void build(const std::vector<cgv::rgba>& PALETTE_COLOR_MAPPING, int width = 5, int height = 5, const PaletteObject shape = PaletteObject::PO_BOX_PLANE);

		/// returns the global id of the instance-counter display button (row 5, center), or -1 if not yet built
		int get_instance_display_id() const { return instance_display_button_id; }

		/// returns the global palette id of right-side shortcut button at position_in_group \p pos (0-12), or -1 if invalid
		int get_shortcut_id(int pos) const { return (pos >= 0 && pos < 13) ? shortcut_ids[pos] : -1; }

		/// position_in_group of the panel toggle buttons inside POG_LEFT_TOOLBAR
		static constexpr int first_toggle_position = 13;
		/// number of buttons on the bottom toggle panel
		static constexpr int num_toggles = 6;
		/// returns the global palette id of panel toggle button \p i
		/// (0 = left panel, 1 = lock side panels, 2 = right panel, 3 = hand/floating mode,
		/// 4 = protect labeled points, 5 = show/hide controller tips)
		int get_toggle_id(int i) const { return (i >= 0 && i < num_toggles) ? toggle_ids[i] : -1; }
		/// global palette id of the display only interaction mode image of the central menu
		int get_mode_indicator_id() const { return mode_indicator_id; }
		/// number of entries of the interaction mode dropup (one per interaction mode)
		static constexpr int num_mode_options = 5;
		/// global palette id of dropup entry \p i (the entry of interaction mode i), or -1
		int get_mode_option_id(int i) const { return (i >= 0 && i < num_mode_options) ? mode_option_ids[i] : -1; }
		/// returns the interaction mode a dropup entry id belongs to, or -1
		int mode_option_of(int id) const {
			for (int i = 0; i < num_mode_options; ++i)
				if (mode_option_ids[i] == id)
					return i;
			return -1;
		}
		/// global palette id of the display only equation image of the control point mode
		int get_cp_equation_id() const { return cp_equation_id; }

		/// function buttons of the TELEPORT and CONFIG modes. Left panel buttons mirror the left
		/// controller shortcuts, right panel buttons the right controller shortcuts.
		enum ModeButton {
			// TELEPORT, left panel
			MB_TP_INSTANT, MB_TP_SET_POINT, MB_TP_NEXT_SP, MB_TP_GOTO_SP, MB_TP_PREV_SP, MB_TP_CLEAR_SP,
			// TELEPORT, right panel
			MB_TP_BG_UP, MB_TP_BG_DOWN, MB_TP_TABLE,
			// CONFIG, left panel
			MB_CFG_SIZE_UP, MB_CFG_SIZE_DOWN,
			// CONFIG, right panel
			MB_CFG_VALUE_UP, MB_CFG_VALUE_DOWN, MB_CFG_CLOD_TOOL, MB_CFG_PROBE_TOOL,
			MB_CFG_APPLY,
			MB_NUM
		};
		/// panels of the mode menus (0: colours, 1: labeling functions, 2: bottom main menu)
		static constexpr int panel_teleport_left = 3;
		static constexpr int panel_teleport_right = 4;
		static constexpr int panel_config_left = 5;
		static constexpr int panel_config_right = 6;
		/// returns the global palette id of mode button \p b, or -1 if invalid
		int get_mode_button_id(int b) const { return (b >= 0 && b < MB_NUM) ? mode_button_ids[b] : -1; }
		/// returns the mode button a global palette id belongs to, or -1
		int mode_button_of(int id) const {
			for (int b = 0; b < MB_NUM; ++b)
				if (mode_button_ids[b] == id)
					return b;
			return -1;
		}
		/// panel mode button \p b is placed on
		static int mode_button_panel(int b) {
			if (b <= MB_TP_CLEAR_SP) return panel_teleport_left;
			if (b <= MB_TP_TABLE) return panel_teleport_right;
			if (b <= MB_CFG_SIZE_DOWN) return panel_config_left;
			return panel_config_right;
		}

	private:
		int instance_display_button_id = -1;
		int mode_indicator_id = -1;
		int cp_equation_id = -1;
		std::array<int, 13> shortcut_ids{{-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1}};
		std::array<int, num_toggles> toggle_ids{{-1,-1,-1,-1,-1,-1}};
		std::array<int, MB_NUM> mode_button_ids;
		std::array<int, num_mode_options> mode_option_ids{{-1,-1,-1,-1,-1}};
	};

}