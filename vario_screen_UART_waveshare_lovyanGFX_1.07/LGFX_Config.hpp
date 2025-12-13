// Fichier : LGFX_Config.hpp

#define LGFX_USE_V1 // Indique que nous utilisons la version 1 de LovyanGFX

#include <LovyanGFX.hpp> // Inclut le fichier principal

// Maintenant, les chemins des composants comme LGFX_SPI.hpp sont accessibles
class LGFX : public lgfx::LGFX_Device {
private:
  // Note: ces classes sont maintenant définies dans <LovyanGFX.hpp>
  lgfx::Bus_SPI _bus;
  lgfx::Panel_ST7789 _panel;
  lgfx::Light_PWM _light;
public:
  LGFX(void)
  {
    { // Configuration du Bus SPI
      auto cfg = _bus.config();
      cfg.freq_write = 40000000; // Fréquence SPI pour l'écriture (Hz)
      cfg.pin_sclk = 7;   // Broche SCK
      cfg.pin_mosi = 6;   // Broche MOSI
      cfg.pin_miso = -1;  // MISO non utilisé en mode écriture seule
      cfg.pin_dc   = 15;   // Broche Data/Command (DC)
      _bus.config(cfg);
    }
    _panel.setBus(&_bus); // Connecte le panneau au bus
    
    { // Configuration de l'écran ST7789
      auto cfg = _panel.config();
      cfg.panel_width      = 172;  // Largeur réelle de la zone d'affichage
      cfg.panel_height     = 320;  // Hauteur réelle de la zone d'affichage
      cfg.offset_x         = 34;   // Décalage X (à ajuster si l'image est tronquée)
      cfg.offset_y         = 0;    // Décalage Y
      cfg.pin_cs           = 14;    // Broche Chip Select (CS)
      cfg.pin_rst          = 21;    // Broche Reset (RST)
      cfg.invert           = true; // Inversion des couleurs (souvent nécessaire pour le ST7789)
     // cfg.rotation         = 0;    // 0 = Portrait
     // cfg.len_without_dc   = false;
      cfg.memory_width     = 172;
      cfg.memory_height    = 320;
      cfg.rgb_order        = false; // Ordre des couleurs (false=BGR, true=RGB, à vérifier)
      _panel.config(cfg);
    }
    
    { // Configuration du rétroéclairage (Backlight)
      auto cfg = _light.config();
      cfg.pin_bl = 22; // Broche de contrôle du rétroéclairage
      cfg.invert = false; // Inversion du signal (false = HIGH=ON)
      cfg.freq   = 12000; // Fréquence PWM
      cfg.pwm_channel = 7;
      _light.config(cfg);
      _panel.setLight(&_light); // Connecte le rétroéclairage au panneau
    }

    setPanel(&_panel); // Définit le panneau actif
  }
};
