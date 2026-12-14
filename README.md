# Top dengeleyen robot

Üstteki kamera beyaz topu siyah platformun üstünde bulur, üç servo platformu eğer ve topu ortada tutar.
Bütün hesap XIAO ESP32S3 Sense kartının içinde yapılır. Elektrik gelince kendiliğinden başlar, bilgisayar gerekmez.

![Platformun ve üç kolun hareketi](docs/kinematik.gif)

## Dosyalar

- [Yapım kılavuzu (PDF)](docs/yapim_kilavuzu.pdf): alınacaklar, 3D baskı, devre, montaj, ayar, sorun giderme
- [Formüller (PDF)](docs/formuller.pdf): görüntü işleme, PID, ters kinematik
- `hardware/`: 3D dosyaları. `baski.3mf` hazır baskı projesi, `stl/` tek tek parçalar, `step/` CAD için, `robot.step` robotun tamamı
- `src/`: robotun kodu, ayarlar `src/common/config.h` içinde
- `tools/simulator.html`: tarayıcıda açılan simülatör

## Devre

<img src="docs/devre.png" width="560" alt="Güç kartı, XIAO, üç servo ve adaptörün bağlantısı">

| Servo | Pin | Direk saat 12'deyken yeri |
|---|---|---|
| 1 | D0 | saat 9 |
| 2 | D1 | saat 5 |
| 3 | D3 | saat 1 |

5 V adaptör sadece servoları besler, XIAO'nun 5V pinine bağlanmaz. XIAO elektriğini USB'den alır. GND ortaktır.

## Yükleme

[PlatformIO](https://platformio.org/install/cli) kurulu olsun.

```sh
pio run --target upload
pio device monitor
```

## Tuşlar

| Tuş | Ne yapar? |
|---|---|
| `b` / `l` | Dengele / düz dur |
| `s` | Servo testi |
| `x` / `c` | Direğe doğru eğ / daire çiz |
| `1` `2`, `3` `4`, `5` `6` | kp, ki, kd azalt / artır |
| `7` `8` | Kamera pozlaması azalt / artır |
| `q` `w` `e` | Kol 1, 2, 3 yukarı (büyük harf: aşağı) |

Tuşla yapılan ayar kart kapanınca silinir. Kalıcı olması için `src/common/config.h` dosyasına,
kol ayarını `src/servo/ik_3rrs.h` dosyasına yaz.

## Kamera resmi

Seri ekran kapalıyken çalıştır. Kartın gördüğü resmi `frame.png` olarak kaydeder.

```sh
~/.platformio/penv/bin/python tools/get_image.py frame.png
```
