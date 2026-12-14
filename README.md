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

## Ayar

Sayıyı dosyada değiştir, sonra yeniden yükle.

| Ne? | Nerede? |
|---|---|
| Denge (PID) | `src/common/config.h`: `PID_KP`, `PID_KI`, `PID_KD` |
| Kamera ışığı | `src/common/config.h`: `CAMERA_EXPOSURE` |
| Platformun görüntüdeki yeri | `src/common/config.h`: `PLATFORM_CENTER_X_PX`, `PLATFORM_CENTER_Y_PX` |
| Platformun düzlüğü | `src/servo/ik_3rrs.h`: `SERVO_CENTER` |

## Kamera resmi

Seri ekran kapalıyken çalıştır. Kartın gördüğü resmi `frame.png` olarak kaydeder.

```sh
~/.platformio/penv/bin/python tools/get_image.py frame.png
```

## Katkı yapanlar

- Ali Sinan Cobani
- Betul Celik
- Zeynep Yildirim

## Lisans

[MIT](LICENSE)
