# Ball Balancing Robot: Revizyon 2 (geri bildirimler uygulandı)

**Baskı için tek dosya:** `BallBalancer_rev2_X1C.3mf`. İçinde 6 plaka var, X1C + 0.4 nozul + PLA Matte + dokulu plakaya göre ayarlı. Parça bazlı ayarlar (duvar, doluluk, brim) da içinde.

## Geri bildirim → yapılan değişiklik

| Geri bildirim | Ne yapıldı |
|---|---|
| Rotil ile top_ring kulakları arasında boşluk olmamalı | top_ring'deki her kulağın iç yüzüne 2.5 mm'lik pul çıkıntısı (Ø7) eklendi. Kulaklar arası 13.0 mm'den **8.0 mm**'ye indi, yani SA5 bilyesinin genişliği kadar. Bilye artık sıkışıyor, gövdesi serbestçe dönüyor. |
| Tüm vida ve bağlantı elemanları çizime eklensin | `Montaj_tum_baglanti_elemanlari.step` dosyasında **127 parça** var: bütün cıvata, somun, ara parça, rulman, rotil, T-somun, sigma profil, MG90S, XIAO ve DC jak, isimleriyle. |
| Basit kinematik simülasyon | `kinematik/` klasöründe ters kinematik, çalışma alanı, tork kontrolü, animasyon ve ESP32 kodu var. Sonuçlar aşağıda. |
| Vida deliklerine 0.3 mm çap toleransı | Bütün geçiş delikleri nominal +0.3 mm oldu: M3 → **3.3**, M4 → **4.3**, M5 → **5.3**. Bu hem yeni parçalara hem orijinal parçalara (Middle, Bottom, top_panel, top_ring, Link1) uygulandı. Kendinden kılavuzlu vida pilotları (M2 → 1.7) ve ısıl ek cepleri (Ø4.2) bilerek değiştirilmedi. |
| Kamera kulesi yerine profil | Basılı direk kaldırıldı. Yerine **20x20 sigma profil (550 mm)** geldi. Profil basılı ayağın 98 mm derinliğindeki yuvasına oturuyor (yuva 20.3 mm) ve 2 adet M5 + T-somun ile sıkılıyor. Kamera kolu profile 4 adet M5 + T-somunla yan kanallardan bağlanıyor ve profil boyunca istenen yüksekliğe kayabiliyor. |
| Kenarlar yuvarlansın, özellikle servo yuvası | Base'deki servo duvarlarının plakaya birleştiği köşeler **R3**, destek kanatlarının kökleri ve duvar uçları **R2** ile yuvarlandı. Ayak ve kamera kolunun dış kenarları da yuvarlatıldı. |
| Topoloji optimizasyonu | Link2 ve kamera kolu 2B SIMP ile optimize edildi. Sonuçlar aşağıda. |

## Rev 2.1: ikinci geri bildirim turu

| Geri bildirim | Ne yapıldı |
|---|---|
| Eklem cıvatasında çarpışma var | Doğruydu: M4x20'nin ucu nötr pozda Base kenarına değiyordu, somun da 0.4 mm yakındaydı. Base'de eklem donanımının (somun, cıvata ucu, Link1 gözü) tüm krank hareketi boyunca geçtiği yol için kenardan boşluk açıldı. Artık cıvata 2.6 mm, somun 5.1 mm uzakta. Kontrol daha sıkı yapıldı: en küçük temas ve 0.3 mm'den yakın geçişler de sayılıyor. Nötrde ve 8 yönde 15° eğimde sıfır sorun. |
| "Bu yüzey neden var" (Base'de ince duvar) | Duvar radyuslarını yapabilmek için kullandığım geçici dolgu, plakadaki dikdörtgen pencereye ve orta deliğe taşmıştı (her kolda yaklaşık 1 mm'lik ince bir duvar). Kaldırıldı, plakada orijinalde olmayan malzeme kalmadı. |
| Vida yüzeyini uzat, profilin yanına sıfır otursun, 20 mm kenarın sonuna kadar gelsin | Kamera kolu kelepçesinin yanakları profilin yan yüzüne **boşluksuz** (y = ±10) oturuyor ve 20 mm'lik yüzün **sonuna kadar** (dış kenar) uzanıyor. Kalınlık 4 → 5 mm, yükseklik 50 → 60 mm. Cıvatalar 36 mm arayla (12 ve 48 mm). |
| Mavi parçanın köşelerini yuvarlat | Kelepçenin arka köşeleri R4, yanak uçları R1.5, üst ve alt kenarları R1–1.5. Base plakasındaki 12 keskin köşe (kanal ve çentikler) de R2 ile yuvarlandı. |
| (Baskı) Kamera kolunda havada kalan çıkıntı uyarısı | 3MF'te bu parça için **ağaç destek, sadece tablaya** ayarı hazır. Artık elle açmana gerek yok. |

## Kinematik simülasyon sonuçları (3-RRS, CAD ölçüleriyle)

- **Önemli bulgu:** Orijinal montajdaki pozda krank ile Link1 neredeyse aynı doğrultudaydı. O yükseklikte platform sadece **3–6°** eğilebiliyordu.
- **Yeni nötr poz:** Rotil bilyeleri 82 mm yükseklikte, platform üstü 103 mm'de, **krank yataydan 24.2° yukarıda**. Bu pozda platform her yöne **18.5–21.6°** eğilebiliyor.
- 15° eğimde 8 farklı yönde, bütün vidalar dahil 127 parçada **çarpışma yok**. Krankın serbest hareket aralığı yatay ±(−4°…+86°).
- 1° platform eğimi için servo en fazla yaklaşık 1.65° dönüyor.
- Platformun istenmeyen yan hareketi en fazla 2.4 mm ve 2° dönme. ESP32 kodu bunu hesaba katıyor.
- En kötü durumda statik servo torku **0.36 kg·cm**. MG90S'in durma torku yaklaşık 1.8 kg·cm olduğu için yükün yaklaşık %20'si kullanılıyor.
- `esp32/ik_3rrs.h` dosyası tam ters kinematik yapıyor (Newton). PC'de derlenip Python modeliyle karşılaştırıldı, en büyük fark 0.003°.

**Horn montajı (önemli, değişti):** Servoya 90° (1500 µs) komutu ver. Link2'yi yataydan yaklaşık **24°** yukarı, dışarı doğru bakacak şekilde tak. Önceki notta 56° yazıyordu, o artık geçersiz. Sonra koddaki `SERVO_CENTER` ve `SERVO_SIGN` değerlerini platform tam düz olacak şekilde ayarla.

## Topoloji optimizasyonu (2B SIMP, PLA E = 3.5 GPa)

| Parça | Yük durumları | Sonuç |
|---|---|---|
| **Link2** (krank) | Pimde ±4 N dik (servo durma torku), ±6 N eksenel | Gövde alanı **%16 azaldı**. Horn cebi ve vida yarığı korunan bölge. En kötü esneme 0.015 → 0.024 mm, yani ihmal edilebilir. En ince eleman ≥2.5 mm (baskıya uygun). |
| **Kamera kolu** | Uçta 2 N düşey, ±1 N ileri-geri | **%17 daha az malzeme**, düşey sehim **23.9 → 3.9 µm (≈6× daha rijit)**. Kafes yapısı oluştu. |

Bu parçalardaki yükler çok küçük. Optimizasyonun asıl faydası kamera kolunda: daha az titreşim, daha net görüntü. Link2'de kazanç birkaç gram.

## Baskı notları

- Kamera kolu dik basılıyor: profile oturan kelepçe tarafı tablada, 133 mm yükseklik. 3MF'te 6 mm'lik **brim** otomatik açık.
- Profil ayağı yan yatık basılıyor. Profil yuvasının tavanı 20 mm'lik bir köprü; X1C bunu sorunsuz basar.
- Link1, Link2 ve ayak: 4 duvar, %40 doluluk. Base: 3 duvar. 3MF'te bunlar hazır.

## Doğrulanmamış varsayımlar

- **Sigma profil:** 20x20 B tipi, kanal 6 mm, M5 T-somun varsaydım. Kamera kolundaki kilit ve T-somun yerleri buna göre. Alırken kanal genişliğine dikkat et.
- **Isıl ekler:** Orijinal Base ve top_ring'deki Ø4.2 delikleri M3 ısıl ek (heat-set insert) cebi olarak yorumladım: kısa M3 vida + Ø4.2 cep yapısından. Orijinal yazarın notu varsa ona bak.
- **MG90S ölçüleri:** TowerPro nominal değerleri kullanıldı. Klon servolarda ±0.5 mm fark olabilir.
- **Gerçek dünya testi:** Hiçbir şey fiziksel olarak denenmedi. İlk baskıdan sonra küçük ayarlar beklenir.
