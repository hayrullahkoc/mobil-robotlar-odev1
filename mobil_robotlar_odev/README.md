# LiDAR Tabanlı Otonom Navigasyon ve Sensör Füzyonu

Bu proje, Bursa Teknik Üniversitesi Mekatronik Mühendisliği **Mobil Robotlar** dersi kapsamında geliştirilmiş bir 2B otonom navigasyon ve lokalizasyon simülasyonudur. Projede non-holonomic bir mobil robotun, LiDAR ve iç sensör (IMU/Enkoder) verilerini birleştirerek bilinmeyen bir ortamda engellerden kaçınıp hedefe ulaşması hedeflenmiştir.

## 🚀 Proje Özellikleri

* **2B Simülasyon Ortamı:** Rastgele yerleştirilmiş 12+ engel içeren 100x100 metrelik dinamik harita.
* **Sensör Füzyonu (Lokalizasyon):** Gürültülü enkoder ve LiDAR verilerinin Genişletilmiş Kalman Filtresi (EKF) kullanılarak birleştirilmesi.
* **Otonom Navigasyon:** Potansiyel Alan Yöntemi (APF) ile dinamik engelden kaçınma ve hedefe yönelme.
* **LiDAR Veri İşleme:** Ham sensör verilerinin Hareketli Ortalama (Moving Average) filtresi ile temizlenmesi ve mesafe tabanlı engel kümeleme.
* **Sıkışma Kurtarma (Local Minima):** Robotun APF'nin zayıf noktası olan yerel minimumlara (U şeklinde engeller) takılmasını engelleyen geçmiş hafıza tabanlı kurtarma algoritması.

## 🛠️ Kurulum ve Gereksinimler

Bu simülasyon Python 3 ile geliştirilmiştir. Projeyi çalıştırmak için aşağıdaki kütüphanelerin sisteminizde yüklü olması gerekmektedir:

```bash
pip install numpy matplotlib

Nasıl Çalıştırılır?

Depoyu bilgisayarınıza indirdikten sonra, terminal veya komut satırı üzerinden ana dizine giderek aşağıdaki komutu çalıştırmanız yeterlidir:

Simülasyon başladığında matplotlib arayüzü üzerinden robotun hareketini, LiDAR ışınlarını ve EKF tahminini canlı olarak izleyebilirsiniz. Robot hedefe ulaştığında animasyon duracak ve 3 adet hata analizi/sensör görselleştirmesi penceresi (Şekil 1, 2, 3) otomatik olarak açılacaktır.

Çıktılar ve Analiz
Simülasyon sonucunda sistem şu analiz grafiklerini üretir:

Yol Planı ve Lokalizasyon: Ortam haritası üzerinde Planlanan Yol, Gerçek Rota (Ground Truth), Dead Reckoning ve EKF tahmin rotalarının karşılaştırması.

Hata Analizi (RMSE): Sensör füzyonu (EKF) ile kümülatif konum hatasının (Dead Reckoning) zaman bazlı değişimi.

Sensör Görselleştirmesi: Ham LiDAR ölçümleri ile hareketli ortalama filtresinden geçirilmiş pürüzsüzleştirilmiş verinin karşılaştırması.

Geliştiriciler: 

Hayrullah Koç

Ders Sorumlusu: Dr. Öğr. Üyesi Oğuz Mısır