# 2D Fizik Motoru (Raylib)
C++ ile yazılmış, öğrenme amaçlı 2d bir fizik motoru

![demo](docs/demo.gif)

## Özellikler
- Dışbükey çokgenlerde çarpışma 
- AABB ve SAT ile çarpışma kontrolü
- Sürtünme ve Esneklik
- Spatial Hashing
- Yarı örtük euler entegrasyonu
- İp ile kısıtlama 
- Fare ile cisim tutma
- Raygui tabanlı spawner paneli

## Derleme
```bash
git clone link_to_repo
cd raylib-physics
cmake -B build
cmake --build build --config Release
build\Release\physics.exe
```
Sadece Windows'ta test edildi
## Eksiklikler
- Spawner sekmesinde ağırlık seçeneği yok
## Kontroller
|Tuş|İşlev|
|-|-|
|Sol tık|Cisim sürükleme|
|Q|Cisim oluşturur|
|C|İp bağlar|
|R|Sahneyi sıfırlar|
|Space|Fizik hesaplamalarını durdurma ve devam ettirme|
|WASD|Kamera hareketi|
|Fare tekeri|zoom|
|Spawner düğmesi|Q ile oluşturulacak cismin özelliklerini ayarlar|
## Notlar
- createBody() kütleyi ters kütle olarak alır bir cismi daha ağır yapmak istiyorsanız 0'a yaklaştırın
- createBody()'de genişlik ve yükseklik yarım ölçüdür

## Step Akışı
1. Kuvvetler uygulanır, hız ve konumlar güncellenir
2. Spatial hash ile grid oluşturulur
3. 32 iterasyon boyunca ip kısıtlamaları ve çarpışmalar önce AABB sonra SAT ile tespit edilir ve çözümlenir
4. Küçük hızlar silinir

## Bilinen Sorunlar
- Titreme (Kısmen çözüldü)
- Zaman adımı sabit değil
- Ekranda fare konumu kayabilir

## Eklenmesi Planlananlar
- Sweep and Prune (Spatial Hashing'in yerine)
- Daha düzgün kontroller

## Lisans
MIT [LICENSE](LICENSE)
