"""Advanced RF front-end controls — exposes the raw knobs that the
normal V/div / coupling / BWL combo hides.

Intended for calibration, characterization, and troubleshooting: the
user can override the VGA code, the ADC gain stage, the raw frontend
byte, and kick off an offset-DAC centering sweep. Writes go straight
to the peripheral drivers — any subsequent high-level
``scope.configure_channel(...)`` call will overwrite these values.
"""

import dearpygui.dearpygui as dpg


# Gain values accepted by HAD1511ADCDriver.set_gain().
ADC_GAIN_STEPS_DB = [0, 2, 4, 6, 9]


class AdvancedRFPanel:
    """Modal dialog with the low-level AFE controls for one channel."""
    def __init__(self, scope, ch):
        self.scope = scope
        self.ch = ch
        self.tag = f"rf_adv_modal_{ch}"

    def open(self):
        # Rebuild each time so defaults reflect current values.
        if dpg.does_item_exist(self.tag):
            dpg.delete_item(self.tag)
        with dpg.window(label=f"Advanced RF — CH{self.ch + 1}",
                        modal=True, tag=self.tag, no_close=False,
                        width=360, height=280, pos=(200, 150)):
            dpg.add_text("Low-level AFE overrides", color=(255, 200, 100))
            dpg.add_text("Any high-level change (V/div, coupling, BWL)\n"
                         "will overwrite these values.",
                         color=(160, 160, 160), wrap=340)
            dpg.add_separator()

            # VGA code: 0-255 (AD8370 analog VGA).
            vga_default = self._read_vga_hint()
            dpg.add_text("VGA code (0-255)")
            dpg.add_slider_int(default_value=vga_default, min_value=0, max_value=255,
                               width=-1, tag=f"{self.tag}_vga",
                               callback=self._on_vga)

            # ADC gain stage.
            adc_default = self._read_adc_gain_hint()
            dpg.add_text("ADC gain stage (dB)")
            dpg.add_combo([str(g) for g in ADC_GAIN_STEPS_DB],
                          default_value=str(adc_default),
                          width=80, tag=f"{self.tag}_adc_gain",
                          callback=self._on_adc_gain)

            # Raw frontend byte.
            fe_default = self._read_frontend_byte_hint()
            dpg.add_text(f"Frontend byte (0x00-0xff) — current hint: 0x{fe_default:02x}")
            dpg.add_input_text(default_value=f"0x{fe_default:02x}",
                               width=100, tag=f"{self.tag}_fe_raw",
                               on_enter=True, callback=self._on_frontend_raw)

            dpg.add_separator()
            with dpg.group(horizontal=True):
                dpg.add_button(label="Center (offset DAC sweep)",
                               callback=self._on_center, width=220)
                dpg.add_button(label="Close",
                               callback=lambda: dpg.delete_item(self.tag),
                               width=80)
            dpg.add_text("", tag=f"{self.tag}_status", color=(140, 200, 140))

    # ----- readback helpers (best-effort: driver doesn't expose getters) ------

    def _read_vga_hint(self):
        return 128

    def _read_adc_gain_hint(self):
        return 0

    def _read_frontend_byte_hint(self):
        try:
            return int(self.scope.frontend.frontend_values[self.ch]) & 0xFF
        except Exception:
            return 0x40

    # ----- callbacks ----------------------------------------------------------

    def _status(self, msg):
        try:
            dpg.set_value(f"{self.tag}_status", msg)
        except Exception:
            pass

    def _on_vga(self, sender, value):
        try:
            self.scope.frontend.set_vga(self.ch, int(value))
            self._status(f"VGA = {int(value)}")
        except Exception as e:
            self._status(f"VGA write failed: {e}")

    def _on_adc_gain(self, sender, value):
        try:
            gain = int(value)
            adc = self.scope.adcs[self.ch // 2]
            adc.set_gain(gain)
            self._status(f"ADC gain = {gain} dB")
        except Exception as e:
            self._status(f"ADC gain write failed: {e}")

    def _on_frontend_raw(self, sender, value):
        try:
            text = value.strip()
            if text.lower().startswith("0x"):
                b = int(text, 16)
            else:
                b = int(text)
            b &= 0xFF
            # We replace the cached value entirely rather than OR-ing.
            self.scope.frontend.frontend_values[self.ch] = b
            self.scope.frontend.set_frontend(self.ch, b)
            self._status(f"Frontend = 0x{b:02x}")
        except Exception as e:
            self._status(f"Raw frontend write failed: {e}")

    def _on_center(self):
        try:
            self._status("Centering… (offset DAC sweep)")
            self.scope.frontend.center(self.ch)
            self._status("Centered.")
        except Exception as e:
            self._status(f"Center failed: {e}")
