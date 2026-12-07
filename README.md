# Lidar Verisi İşleme ve Geometri Analizi

![C](https://img.shields.io/badge/Language-C11-A8B9CC?style=flat&logo=c&logoColor=black)
![libcurl](https://img.shields.io/badge/Network-libcurl-073551?style=flat)

C11 ile geliştirilmiş; uzak sunucudan LIDAR tarama verilerini (`.toml`) indirip ayrıştıran, kutupsal ölçümleri kartezyen koordinatlara dönüştüren ve doğru parçaları ile kesişim noktalarını hesaplayan geometri analizi programı.

## Özellikler

- **Otomatik Veri İndirme:** `libcurl` kullanarak güncel LIDAR tarama dosyasını `temp.toml` olarak indirir.
- **Ölçüm Ayrıştırma:** Açı, mesafe ve `ranges` dizilerini okuyarak geçerli tarama noktalarını (`noktalar.dat`, `kalannoktalar.dat`) üretir.
- **Doğru ve Kesişim Analizi:** Tespit edilen doğruları (`dogru0.dat` – `dogru4.dat`) ve doğrular arası kesişim verilerini (`dogru*_ile_dogru*_kesisimi.dat`) ayrı `.dat` dosyalarına kaydeder.
- **Örnek Çıktılar:** Depoda örnek tarama ve kesişim veri dosyaları hazır olarak yer alır.

## Gereksinimler

- C11 destekli derleyici (ör. `gcc`)
- `libcurl` geliştirme kitaplığı (`-lcurl`)
- Standart matematik kitaplığı (`-lm`)

## Derleme ve Çalıştırma

```bash
gcc -std=c11 main.c -o lidar -lcurl -lm
./lidar
```

> **Not:** Program çalıştırıldığında `main.c` içinde tanımlı adresten `temp.toml` dosyasını indirmek için ağ erişimi gerektirir.
