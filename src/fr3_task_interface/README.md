# Kullanıcı seçimi ve raf planı

## Menüden Gazebo aktarımı

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
source log/prism_install/local_setup.bash
ros2 run fr3_task_interface task_menu --profile mixed \
  --state "$PWD/log/task_interface_mixed/state.json"
```

`2 Görev hazırla` ile kaynak ve hedefi seç. `8 Tek görev çalıştır` ile
listeden görevi seç. Menü, geometriden 40 mm küp, 60 × 40 × 35 mm prizma
veya 40 mm çaplı, 60 mm boylu silindir profilini seçer. Sahne dolu
bölmelerdeki diğer nesneleri de içerir.

`9 Sırayla çalıştır` görevleri hazırlanma sırasıyla tek Gazebo oturumunda
yürütür. `11 Hazır görevleri koordineli çalıştır` için en az iki görev
hazırla. Sağ kol masadaki nesneyi taşırken sol kol sıradaki nesneyi alır.
Masa üzerindeki ortak alan için izin kontrolleri sürer. Her iki modda da
kuyruğun tamamı doğrulandığında sonuç raf kaydına tek seferde işlenir.
Hata veya kesintide menü önceki raf planını kullanmaya devam eder. Koşunun
girdisi, kısmi ilerleme ve varsa doğrulama raporu `simulation_runs` altında
kalır. Önceki bir Gazebo oturumu açıksa yeni görevi başlatmadan önce kapat.

`10 Raf yolunu yeniden kullan` seçeneği, sağ kolun kontrol edilen raf yolunu
yeniden kullanma kipini bu menü oturumunda açar veya kapatır. Ayar hem tek
göreve hem hazır kuyruğa uygulanır ve koşu raporuna yazılır. Menü ilk açıldığında
ayar kapalıdır. Açık başlatmak için `--reuse-shelf-route` kullanılabilir.

`--reduce-table-timing-points`, sol kolun uzun, düz masa taşıma yolunun
deneysel zamanlamasını açar. Tek görev ve kuyruk bu ayarı koşu raporuna
yazar. Sağ kol ayarı ayrıca seçilebilir.

## Görev kuyruğu ve kol koordinasyonu

### Farklı bölmelere üç aktarım

Çalışma alanının ana dizininde yukarıdaki ROS ortamını yükle. Önceki raf
kayıtlarını korumak için ayrı bir klasör kullan.

```bash
mkdir -p log
run=$(mktemp -d "$PWD/log/menu_cross_XXXXXX") &&
ros2 run fr3_task_interface task_menu --profile mixed --state "$run/state.json" \
  --reuse-shelf-route --reduce-table-timing-points
```

Her satır için menüde `2` seçip kaynak ve hedefi gir.

| Nesne | Raf 1 | Raf 2 |
|---|---|---|
| Prizma 5 | r3c1 | r3c2 |
| Silindir 6 | r3c2 | r2c1 |
| Küp 4 | r2c2 | r4c1 |

`3` ile sırayı kontrol et. `11` tüm hazır görevleri hemen başlatır.
Başarıdan sonra menü toplam süreyi ve güncellenen rafları gösterir.
Bu seçenek başlatma anındaki kuyruğu kullanır. Oturum sırasında yeni
görev girmek için kullanılan `--live` ayrı çalışır.

### Mantıksal kuyruk testi

Kuyruğu sona kadar işleyen, ortak masa kullanımını ve kol aşamalarının
örtüşmesini modelleyen yeni katman eklendi. Kullanım ve fiziksel bağlantı
için kalan işler [PIPELINE.md](PIPELINE.md) dosyasındadır. `queue_check`
yalnızca mantıksal tekrar oynatımı yapar; Gazebo açmaz, robot hareketi
başlatmaz ve canlı raf kaydını değiştirmez. 1, 2 ve 8 görevlik kuyruk,
hata, yarış ve eski oturum olayları dahil paket testlerinin 44'ü geçti.
Bu sonuç eşzamanlı fiziksel aktarım doğrulaması değildir.

## Rümeysa'nın hareket katmanına aktarılacak aday tanımları

```bash
ros2 run fr3_task_interface grasp_candidates \
  --state ~/ros2_ws/log/task_interface_mixed/state.json \
  --out "log/grasp_candidates_$(date +%Y%m%d_%H%M%S).json"
```

Rapor salt okunur raf kaydından hazırlanır; kütle/atalet/sürtünme varsayımlarını, nesne
geometrisini, karşılıklı temas noktalarını, yaklaşma yönlerini ve nominal açıklıkları içerir.
Her nesnede X veya Y ekseninde kapanma, buna dik yatay eksenin iki yönünden yaklaşma olmak
üzere dört aday vardır. Nesne Z ekseni yukarıda kabul edilir; eğik/top-down tutuş seçilmez.

Küp/prizmanın temas noktaları karşıt düz yüzlerin merkezleri, silindirinki yan yüzeyin
karşıt çap noktalarıdır. `approach_direction` nesneye doğru hareketin birim yönüdür;
yaklaşma mesafesi belirlenmemiştir. Noktalar nesne yerel koordinatlarındadır; geometrik merkez
**TCP hedefi değildir**. Bağdaştırıcı nesne→dünya dönüşümünü ve el/TCP geometrisini uygulamalıdır.

Mevcut görev kodu iki parmağa `command(0.04, false)` gönderdiği için nominal çalışma açıklığı
80 mm kabul edilir; bu bir donanım üst sınırı iddiası değildir. Hazırlık açıklığı nesne
genişliği + her yanda 2 mm paydır. 60×40×35 mm prizmada toplam 64/44 mm; 40 mm çaplı
silindirde toplam 44 mm çıkar. Parmak başına nominal hazırlık değerleri bunların yarısıdır.
Bu dönüşüm de parmak temas geometrisi ve kontrolcü eşlemesiyle doğrulanmalıdır.

`width_check=pass` yalnızca açıklık kontrolüdür. Hiçbir aday IK/raf çarpışması, temas kuvveti,
kaldırma, kayma, dönme veya yerleştirme açısından onaylanmış sayılmaz. Özellikle silindirin
eğri yüzeyinde temas ve burulma ayrıca sınanmalıdır. Kapatma/kuvvet komutu hesaplanmaz;
`closing_command=null`, `status=not_validated` ve `execution_enabled=false` tutulur.
Bu rapor hareket katmanına otomatik gönderilmez; mevcut küp koduna prizma veya silindiri
küp gibi çalıştırma bağlantısı eklenmez. Mevcut çıktı dosyasının üzerine yazılmaz.

## Bağımsız fizik/denge kontrolü

```bash
ros2 run fr3_task_interface object_physics_check \
  --state ~/ros2_ws/log/task_interface_mixed/state.json \
  --out "log/object_physics_$(date +%Y%m%d_%H%M%S)"
```

Sekiz nesne homojen rijit cisim olarak modellenir; varsayımsal kütle her biri için 0.05 kg,
sürtünme katsayısı 1.0'dır. Kutu/prizmada Ixx=m(y²+z²)/12 ve karşılıkları; dik silindirde
Ixx=Iyy=m(3r²+h²)/12, Izz=mr²/2 kullanılır. Atalet merkezi geometri merkezidir.
Bu parametreler ölçülmüş malzeme veya doğrulanmış kavrama parametreleri değildir.

Raflar sabit, nesneler dinamik; yerçekimi −9.81 m/s² ve adım 1 ms'dir. Nesneler yüzeyin
1 mm üstünden başlatılır. Beş simülasyon saniyesinin son ikisinde her nesne için:
yatay hata ≤1 mm, taban/yüzey farkı ≤0.5 mm, dikey eksen eğimi ≤1°, dikey hareket aralığı
≤0.2 mm kontrol edilir. En az 20 ayrı zaman damgası, ≥1.8 s kapsama ve en fazla 0.2 s
ölçüm aralığı gerekir. Geçiş raporu `results.json`, sahne `world.sdf` ve Gazebo çıktısı
`gazebo.log` olarak saklanır. Kontrol yalnızca rafta dinlenmeyi ölçer; kuvvet sensörlü
temas, yatay itme/sürtünme, kavrama veya iki kolla taşıma testi değildir. Raf kaydı değişmez.

Dinamik nesneleri görüntülü izlemek için:

```bash
ros2 run fr3_task_interface object_preview --physics \
  --state ~/ros2_ws/log/task_interface_mixed/state.json
```

`--physics` verilmezse önceki sabit görsel önizleme açılır. Her iki mod da robotlardan
bağımsızdır; mevcut aktarım launch dosyalarını veya denetleyicileri değiştirmez.

## Gazebo nesne önizlemesi

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ros2 run fr3_task_interface object_preview \
  --state ~/ros2_ws/log/task_interface_mixed/state.json
```

İki açık bölmeli raf ve kayıtlı nesneler gösterilir: küp mavi, prizma turuncu, silindir yeşildir.
Kayıttaki gerçek şekil tanımları, boş/dolu bölmeler ve nesnenin kendi yüksekliği kullanılır;
hazırlanmış görevler taşınmış gibi gösterilmez. Nesne alt yüzeyi rafın üst yüzeyine yerleştirilir.
Raf geometrisi mevcut `compartment_layout` ve U düzeninden okunur; Gazebo Z farkı 0.05 m'dir.

Bu **sabit görsel önizleme**dir: nesneler statiktir; dinamik fizik, kütle, sürtünme, kavrama,
ulaşılabilirlik veya MoveIt doğrulaması yapılmaz. Robot/controller/ROS köprüsü başlatılmaz.
Gazebo ayrı `GZ_PARTITION` ve `fr3_object_preview` dünyasında açılır. Raf kaydı değiştirilmez.
Belirsiz konumlar ve bölmeye sığmayan nesneler sessizce çizilmez; hata bildirilir.

Menüde tanım değiştikten sonra önizlemeyi kapatıp yeniden açın; canlı güncelleme yoktur.
Ctrl+C önizlemeyi kapatır. Yalnızca SDF üretmek için `--generate-only` eklenebilir;
`--out yeni_dosya.sdf` mevcut bir dosyanın üzerine yazmaz. `--headless` görüntüsüz açar.

## Raf planındaki nesne profilleri

Yeni karışık planı, önceki kayıtları koruyarak ayrı dosyada aç:

```bash
ros2 run fr3_task_interface task_menu --profile mixed \
  --state ~/ros2_ws/log/task_interface_mixed/state.json
```

Karışık plan 3 küp (40×40×40 mm), 3 dikdörtgen prizma (60×40×35 mm) ve 2 dik silindir
(40 mm çap, 60 mm yükseklik) içerir. Raf 2 boştur. 6 nesne boyutlarını gösterir; 7 ile
göreve ayrılmamış bir nesnenin plan tanımı değiştirilebilir. Ayrılmış nesne için önce görev
iptal edilmeli. Fiziksel aktarım başlamış planlarda tanım değişikliği kapalıdır.

Boyutlar nesne yerel X/Y/Z eksenlerindeki sınır kutusudur ve metre cinsinden saklanır.
Dik silindirde X=Y=çap, Z=yükseklik; dışa aktarımda yarıçap çapın yarısı olarak hesaplanır.
Görev dosyası protokolü 2'dir; her istekte şekil, boyut, ilkel geometri ve
`grasp_validation=not_validated` bulunur. Eski kayıtlar otomatik karışık plana çevrilmez.

Bu örnek boyutlar henüz raf erişimi, parmak teması, kavrama veya fiziksel aktarım açısından
doğrulanmadı. Simülasyondaki nesneleri değiştirmez. Sonraki bağdaştırıcı, kutu dışındaki
nesneleri küp kabul etmek yerine açıkça desteklediği geometri/kavrama modeliyle çalışmalıdır.

Görev hazırlama ve dışa aktarma seçenekleri raf kaydı üzerinde çalışır. Gazebo aktarımı
menüde ayrı bir seçimdir. İlk kullanımda raf 1'in sekiz bölmesi 4 cm küplerle
dolu, raf 2 boş olarak planlanır. Bu ilk kayıt fiziksel sensör ölçümü değildir.

## Menü

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ros2 run fr3_task_interface task_menu --state ~/ros2_ws/log/task_interface/state.json
```

1. Raf planını görüntüle.
2. Raf 1'den kaynak ve raf 2'den hedef seç (`r3c1` = 3. satır, 1. sütun).
3. Hazır görevleri görüntüle, iptal et veya JSON dosyasına aktar.

Dışa aktarımda (5) varsayılan tam dosya yolu gösterilir; Enter bu yolu kullanır.
Farklı bir yol girilecekse dosya adı `.json` ile bitmelidir. Kaydetme sonrası tam yol
ekranda gösterilir; uzantısız bir sözcük dosya adı olarak kabul edilmez.

Satır 1 en üsttedir. Sütun 1 dünya −X, sütun 2 dünya +X yönündedir; iki rafa farklı
taraflardan bakarken ekrandaki sol/sağ ile karıştırılmamalıdır.

Boş/belirsiz kaynağa, dolu/belirsiz hedefe veya başka göreve ayrılmış bölmeye görev hazırlanamaz.
Hazırlık sırasında doluluk değişmez. Menü kapatılıp açıldığında plan ve hazır görevler korunur.
İki süreç aynı dosyayı eşzamanlı değiştiremez; dosya atomik değiştirilir. Bozuk kayıt sessizce
sıfırlanmaz veya üzerine yazılmaz.

## Hareket katmanıyla sonraki entegrasyon

JSON görev dosyası `prepare_only`, `execution_enabled=false` ve
`scene_synchronization_required=true` içerir. Henüz bir yürütücüye bağlı değildir.
Eski launch'ın her testte dünyayı yeniden kurması, kayıtlı raf planıyla fiziksel doluluğun
aynı olduğu anlamına gelmez. Görev dosyasını eski launch'a bağlayıp art arda çalıştırmak
bu aşamada desteklenmez.

Bağdaştırıcının sorumlulukları:

- Gerçek/yeniden kurulan sahneyi raf planıyla eşleştir; nesne kimliklerini doğrula.
- `Inventory.start(task_id, scene_id)` çağrısıyla yalnızca bir görevi çalıştır. Çalışan görevin
  kaynak ve hedefi sonuç gelene kadar belirsizdir.
- Başarıda aynı `scene_id`, boş kaynak ve beklenen nesnenin hedefte olduğu **yeni ölçümlerle**
  doğrulandıktan sonra `Inventory.succeed(...)` çağır. Yalnızca bir başarı logu yeterli değildir.
- Hata/kesintide `Inventory.fail(...)` çağır. Kaynak/hedefi varsayarak doldurma/boşaltma;
  fiziksel durum yeniden doğrulanana kadar yeni görev kabulü bloke edilir.
- Önceki simülasyon oturumundan gelen, yanlış nesneli veya tekrarlanmış sonuç reddedilir.
- Menüde başarı/hata uyduran bir düğme yoktur. Yukarıdaki API, sonraki yürütücü içindir.

Başarılı doğrulama nesneyi tek kimliğiyle kaynaktan hedefe taşır. Nesneler için şekil ve
boyut bilgileri ayrıdır; sonraki aşamada farklı şekil/kavrama tanımları buraya eklenebilir.

## Test

```bash
cd ~/ros2_ws
python3 -m unittest discover -s src/fr3_task_interface/test -v
```
