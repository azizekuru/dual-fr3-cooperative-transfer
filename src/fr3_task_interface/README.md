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

## İki nesneli süre karşılaştırması

Aynı Gazebo oturumunda önce silindir (r3c2 → r4c1), sonra küp (r1c1 → r4c2)
taşınır. Her komut yeni bir oturum ve bağımsız bir raf kaydı oluşturur.
İki paketi derledikten sonra çalışma alanında sırayla çalıştırın.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
source log/prism_install/local_setup.bash
python3 src/fr3_task_interface/scripts/profile_pair.py
python3 src/fr3_task_interface/scripts/profile_pair.py --faster-shelf-transit
python3 src/fr3_task_interface/scripts/profile_pair.py --faster-shelf-transit --reduce-shelf-timing-points
python3 src/fr3_task_interface/scripts/profile_pair.py --faster-shelf-transit --reduce-shelf-timing-points --faster-free-motion
```

Görsel karşılaştırma için tüm komutlara `--gui` ekleyin.
Deneysel seçenek sağ kolun altı parçalı raf yolunda yalnızca ortadaki
dört parçanın hız ölçeğini 0,03'ten 0,045'e çıkarır. Varsayılan kapalıdır.

`--reduce-shelf-timing-points` sağ kolun raf önüne yaklaşma ve indirme
hareketlerinde yönelim sabitse ve mesafe 30 cm'yi aşıyorsa zamanlama
hesabında her sekizinci noktayı ve son noktayı kullanır. İlk yolun tamamı
kontrol edilir. Zamanlanmış yol ara örneklerle yeniden denetlenir. Kontrol
başarısız olursa tam nokta kümesiyle hesap yapılır. Bu seçenek de varsayılan
olarak kapalıdır ve hız ölçeğinden bağımsızdır.

`--faster-free-motion` boş elle yapılan serbest yaklaşma, başlangıç duruşuna
dönüş ve park planlarında MoveIt hız ölçeğini 0,15'ten 0,30'a, ivme ölçeğini
0,10'dan 0,20'ye çıkarır. Hassas giriş, kavrama, taşıma ve bırakma sürelerini
ayrı hesaplayan kod korunur. Eşzamanlı hareketlerde uzun süren kol ortak
süreyi belirler. Bu seçenek varsayılan olarak kapalıdır. Görev menüsünde
`--run-all` ile kullanılabilir.

### Deneysel hız ayarı

`profile_pair.py` ve `task_menu --run-all` için `--speed-stage1`, boş kolun
hız ve ivme ölçeklerini 0,45 ve 0,30 yapar. Sağ kolun altı parçalı raf yolunun
ortadaki dört parçasında ölçek 0,06 olur. İlk yükselme ve son giriş 0,03
olarak kalır. Taşıma sırasında uç nokta hız sınırları değişmez.
Bu seçenek `--faster-free-motion` ve `--faster-shelf-transit` değerlerine
öncelik verir. Varsayılan olarak kapalıdır. Önceki hızlara dönmek için
yalnızca önceki iki hız bayrağını kullanın.

```bash
python3 src/fr3_task_interface/scripts/profile_pair.py --speed-stage1 --reduce-shelf-timing-points --verify fast
```

### Nesne taşıma hız sınırları

`--faster-carry` sol kolun masaya taşıma hareketlerinde ve sağ kolun raf
yolunun ortadaki dört parçasında uç nokta sınırlarını 0,10 m/s ve 0,30 rad/s
yerine 0,15 m/s ve 0,40 rad/s olarak ayarlar. Bu değerler üst sınırdır.
Hassas masa hizalaması, raf içine giriş ve bırakma ayarları korunur.
Seçenek varsayılan olarak kapalıdır. Etkisini ölçmek için aynı komutu
bir kez bu seçenekle, bir kez de bu seçeneği kaldırarak çalıştırın.

```bash
python3 src/fr3_task_interface/scripts/profile_pair.py --speed-stage1 --reduce-shelf-timing-points --verify fast --faster-carry
```

### Küp için doğrudan raf yaklaşımı

`--direct-cube` seçeneği `profile_pair.py` ve `task_menu --run-all` ile kullanılabilir.
Varsayılan kapalıdır. Sağ kol bağımsız çalışırken 40 mm küp için raftan
önce ilerlerken dönmeyi dener. Tek geçiş uygun değilse dönüşü bir ara
noktanın iki yanındaki hareketlere dağıtır. Eşzamanlı
kol hareketlerinde, masa boşaltma görevinde ve diğer şekillerde standart
rota korunur. İki nesneli deneyde bu seçenek son nesneye uygulanır.

Önce olağan rota doğrulanır. Küp kaldırıldıktan sonra ölçülen kavrama ile
Kartezyen ters kinematik, çarpışma, eklem payı, diklik, rafa giriş, bırakma
ve geri çekilme kontrolleri yapılır. Doğrudan yol bu aşamada reddedilirse
standart rota yeniden kontrol edilir. Hareket başladıktan sonra hata olursa
başlangıç konumuna göre planlanan yedek rotaya geçilmez.

```bash
python3 src/fr3_task_interface/scripts/profile_pair.py --speed-stage1 --reduce-shelf-timing-points --verify fast --faster-carry --direct-cube
```

`DIRECT CUBE IK QUALIFIED` satırında `turn_fraction=-1` tek geçişi,
0 ile 1 arasındaki değerler ara noktaya kadar tamamlanan dönüş oranını
gösterir. `DIRECT CUBE IK EXECUTED` yaklaşımın tamamlandığını gösterir. Görev sonucu
ayrıca raf yerleşimine ve sahne doğrulamasına bağlıdır. `summary.json`
içindeki `stage_totals_s.cube_leg_sim` küpün raf hareketleri için planlanan
toplam simülasyon süresidir.

### Gözlem süresi

`profile_pair.py` ve `task_menu --run-all` varsayılan olarak `--verify full`
kullanır. Aynı komuta `--verify fast` ekleyerek kısa gözlemle deneyin.
Doğrudan kuyruk başlatılırken karşılığı `verify:=fast` olur.

| Gözlem | full | fast |
| --- | ---: | ---: |
| Kaldırma ve taşıma sonrası elde tutma | 3 s | 0,6 s |
| Her bir yüzey desteği kontrolü | 1 s | 0,3 s |
| Geri çekilme sonrası yerleşim | 3 s | 0,6 s |

Süreler Gazebo saatine göredir. Bu pencerelerdeki kontrol döngüsünün beklemesi
100 ms'den 20 ms'ye iner. Sensörlerin yayın hızı değişmez. Kısa gözlem geç
başlayan kaymayı kaçırabilir. Kararlılık testlerinde tam süreyi kullanın.
İki modda da temas, konum, eğim ve son sahne kontrolleri uygulanır.

`stage_totals_s.right_route_recheck` kaldırma sonrası rota kontrolünde geçen
toplam süreyi gösterir. `event_counts.right_reduced_passed` ve
`right_reduced_fallback` ön planlama dahil hesaplama sayılarını verir.

`log/pair_profile_*/summary.json` dosyasında `scene_sim_s` iki sahne
doğrulaması arasındaki simülasyon süresidir. `right_leg_sim` sağ kolun
raf yolundaki planlı sürelerin toplamıdır. Aşama süreleri örtüşebilir.
`clocks_consistent` yanlışsa gerçek zaman karşılaştırmasını tekrarlayın.
Eklem hareketi tahminleri yaklaşık 50 ms aralıklarla iki kolun konumlarını
karşılaştırır. Parmak hareketi bu hesaba girmez. 0,5 saniyeyi aşan örnek
aralıkları ayrı tutulur. Yalnızca iki aktarımın da doğrulandığı koşuları
karşılaştırın.

### Silindirin bağımsız raf yaklaşımını ölçme

ROS ve çalışma alanı yüklendikten sonra iki görevi ters sırada çalıştırın.

```bash
python3 src/fr3_task_interface/scripts/profile_pair.py --gui \
  --speed-stage1 --faster-carry --reduce-shelf-timing-points --verify fast \
  --direct-cube --cylinder-last --direct-cylinder
```

`--cylinder-last` önce küpü (r1c1 → r4c2), sonra silindiri (r3c2 → r4c1)
taşır. Varsayılan sıra silindir ve küptür. `--direct-cylinder` seçeneği
`task_menu --run-all` ile de kullanılabilir. Varsayılan olarak sağ kol eşzamanlı çalışırken
veya sol kol bir nesneyle beklerken standart rota korunur.

Yukarıdaki komuta `--paired-direct` eklemek ilk nesnede de doğrudan
yaklaşımı dener. Sağ kol bileğini taşıma sırasında döndürür. Sol kolun
eşleşen hareketleri için iki ayrı taşıma adımı korunur. Tek hamleli
aday yalnızca bağımsız taşıma sırasında denenir. Menü komutunda bu
seçenek için `--run-all --overlap --pipeline` ile birlikte
`--direct-cube`, `--direct-cylinder` veya `--direct-prism` gereklidir.
İlk nesne için `queue_right_0` satırlarında `EXECUTED` kaydını arayın.
Standart rotaya dönüşle de görev başarılı olabilir.

Silindirin doğrudan rotası yalnızca `DIRECT CYLINDER IK EXECUTED` kaydıyla
doğrulanır. Adaylar kontrolleri geçmezse `FALLBACK` ile standart rota
denenir. Yerleştirme sonucunu ayrıca kontrol edin. Karşılaştırma için
aynı komutu yalnızca `--direct-cylinder` seçeneğini çıkararak tekrarlayın.
`summary.json` içindeki `stage_totals_s.cylinder_leg_sim` sağ kolun
silindiri rafa taşırken planlanan hareket sürelerini toplar.

### Önce dikdörtgen prizma, sonra silindir

```bash
python3 src/fr3_task_interface/scripts/profile_pair.py --gui \
  --speed-stage1 --faster-carry --reduce-shelf-timing-points --verify fast \
  --prism-first --direct-prism --direct-cylinder --paired-direct
```

`--prism-first` ile ilk görev 60 × 40 × 35 mm prizmayı r3c1'den r4c2'ye,
ikinci görev silindiri r3c2'den r4c1'e taşır. `--cylinder-last` ayrı bir
küp-silindir senaryosudur. Karşılaştırma için `--prism-first` seçeneğini
koruyup yalnızca `--paired-direct` seçeneğini çıkarın.

Prizmanın dönüşü sırasında yönelime bağlı boyutları kullanılır.
`DIRECT PRISM IK EXECUTED` kısa rotanın uygulandığını gösterir.
`DIRECT PRISM IK FALLBACK` görülürse standart rota denenir. Hedef
bölmeye yerleştirmeyi ayrıca `PRISM SHELF PLACE PASSED` ile doğrulayın.
Prizmanın sağ kol raf hareketlerinin planlanan toplam süresi
`summary.json` içinde `stage_totals_s.prism_leg_sim` alanındadır.

### Tek oturumda üç farklı nesne

```bash
python3 src/fr3_task_interface/scripts/profile_pair.py --gui --trio \
  --speed-stage1 --faster-carry --reduce-shelf-timing-points --verify fast \
  --direct-prism --direct-cylinder --direct-cube --paired-direct
```

Deneme ayrı bir raf kaydıyla başlar. Prizma r3c1 → r4c2, silindir
r3c2 → r4c1, küp r1c1 → r3c2 sırasıyla taşınır. Kaynaklar birinci,
hedefler ikinci raftadır. `--trio` tek başına görev sırasını seçer.
Standart rotaları ölçmek için son satırdaki dört seçeneği çıkarın.

İlk geçişte sağ kol prizmayı taşırken sol kol silindiri alır.
İkinci geçişte sağ kol silindiri taşırken sol kol küpü alır.
Sağ kol son küpü tek başına yerleştirir. `summary.json` içinde
`transitions_verified` her iki geçişte sekizer sıralı ortak hareketin
ölçüldüğünü gösterir. Aktarım sonucu `result` alanındadır. Ölçümü
yeniden incelemek için aynı betiğe `--summarize log/pair_profile_...`
ile koşu dizinini verin.

### Gazebo taşıma hızı deneyi

Üç nesneli komutta `--faster-carry` yerine `--carry-stage2`, `--carry-scale-10` veya
`--carry-stage3` kullanın. Aynı anda tek profil seçilir. Üçüncü aşamada
ilk deneme prizmayı r4c2'ye bırakmadan önce diklik kontrolünde durdu.
`--speed-stage1` boş kol hareketleri
için açık kalabilir. Standart denemeye dönmek için yalnızca taşıma
seçeneğini geri değiştirin.

| Taşıma profili | Yörünge hız ve ivme ölçeği | Doğrusal üst sınır | Açısal üst sınır |
| --- | ---: | ---: | ---: |
| `--speed-stage1 --faster-carry` | 0,06 | 0,15 m/s | 0,40 rad/s |
| `--speed-stage1 --carry-stage2` | 0,08 | 0,25 m/s | 0,65 rad/s |
| `--speed-stage1 --carry-scale-10` | 0,10 | 0,25 m/s | 0,65 rad/s |
| `--speed-stage1 --carry-stage3` | 0,12 | 0,30 m/s | 0,80 rad/s |

`summary.json` içindeki `phase_rates` ilk ve son sahne doğrulaması
arasındaki süreyi sağ kolun her görevde nesne takibine başladığı
anlardan böler. Geçişler planlamayı ve beklemeleri de içerir.
Her bölümün RTF değeri simülasyon süresinin geçen süreye oranıdır.

Üst sınırlar planlanan uç nokta hızını kısıtlar. Eşzamanlı yürütmede
iki kolun süreleri eşitlenirken hareket daha da yavaşlayabilir. Yeni
ayar masa ve raf taşımasında uygulanır. Kavrama girişi, ilk kaldırma,
rafa sokma ve bırakma ayarları korunur. Bu deney yalnızca Gazebo içindir.

### WSLg üzerinde isteğe bağlı NVIDIA seçimi

`profile_pair.py` komutunda `--gui --nvidia` kullanıldığında önce
`glxinfo -B` ile hızlandırılmış NVIDIA D3D12 desteği aranır. Başarılıysa
ayarlar yalnızca başlatılan görev ve alt süreçlerinde geçerlidir.
Kontrol başarısız olursa uyarı verilir ve görev varsayılan grafik
ayarlarıyla başlatılır. `--nvidia` olmadan grafik ortamı aynen korunur
ve glxinfo gerekmez. `profile.json` içindeki `nvidia_probe_renderer`
ön kontrolün sonucudur. Gazebo'nun GPU kullanımını ölçmez.

### Başarılı kavrama duruşunu yeniden deneme

`profile_pair.py` komutuna `--reuse-pregrasp` ekleyip aynı görevleri
iki defa çalıştırın. İlk tam başarılı ölçümde eşzamanlı çalışan sol
kolun 12 cm yaklaşma mesafesindeki uygun duruşları, nesne profili ve
kaynak bölmeye göre `log/pregrasp_seeds.json` dosyasına yazılır.
İlk görev bağımsız olduğu için kapsam dışındadır. Seçenek verilmezse
kayıt okunmaz veya değiştirilmez.

İkinci ölçümde kayıtlı eklem açıları ters kinematik için başlangıç
tahminidir. Güncel sahnede eklem sınırları, çarpışmalar, kavrama girişi,
kaldırma, raftan çıkış ve öngörülen masa rotası tekrar denetlenir.
Taşıma payı en az 0,10 rad ise `PREGRASP SEED ACCEPTED` yazılır.
Aday elenirse `PREGRASP SEED REJECTED` sonrasında normal arama çalışır.
Masa izni alındığında güncel sahneyle yapılan denetim korunur.
Başarısız oturum önceki kayıtları değiştirmez.

### Kavramadan sonra dikey kaldırma

`profile_pair.py --faster-pick-lift` Gazebo'da iki kolun ilk 40 mm dikey
kaldırması için zamanlama katsayısını 0,020'den 0,030'a çıkarır. Ön kontrol
ve hareket aynı katsayıyı kullanır. Yatay raf çıkışı, park hareketi ve
tutma kontrolleri değişmez.

`summary.json` içindeki `pick_lifts` her kol ve görev için plan süresini,
ölçülen yükselmeyi ve tutma kontrolünün bildirdiği en yüksek konum ve açı
sapmasını içerir. Seçenek açıkken eksik tutma kaydı veya yanlış katsayı
ölçümü başarısız kılar. Üçlü koşuda ortak kaldırma sürelerini #2 ve #10
üzerinden karşılaştırın.

### Bırakma sonrası boş tutucuyla geri çekilme

`profile_pair.py --faster-empty-retreat` yalnızca nesne bırakıldıktan sonraki
120 mm geri çekilme planlarını değiştirir. Simülasyonda sol kolun masadan
çekilme ölçeği 0.040'tan 0.060'a, sağ kolun raftan çekilme ölçeği 0.030'dan
0.045'e çıkar. Seçenek verilmezse eski ölçekler kullanılır. Her görev için
iki kolun da seçilen ölçekleri bildirmesi gerekir.

`empty_retreats` bölümünde her kolun eşleştirme öncesi plan süresi bulunur.
Sağ kolun raftan çekilmesi bir sonraki nesnenin masaya hizalanmasıyla
eşzamanlı olduğunda ortak süreyi de inceleyin. Bu iki süreyi toplamayın.

### Yüklü sol kolun kaynak raftan çıkışı

`profile_pair.py --faster-shelf-exit` simülasyonda 40 mm kaldırmadan sonraki
120 mm yatay çıkışın hız ölçeğini 0.030'dan 0.040'a çıkarır. Ön kontrol ve
uygulama aynı ölçeği kullanır. Kaldırma, tutma ve çarpışma kontrolleri korunur.
`shelf_exits` her görev için sol kolun plan süresini ve tutma kontrolünde
bildirilen en yüksek sapmayı kaydeder. İlk çıkış tek kolla yapılır. Sonraki
çıkışlarda ortak süreyi de karşılaştırın (#3 ve üçlü görevde #11).
Sağ kol daha uzun sürüyorsa sol kolun hızlanması ortak süreyi kısaltmayabilir.

### Boş tutucuyla kavrama yaklaşması

`profile_pair.py --faster-grasp-entry` iki kolun kavrama öncesi son yaklaşma
ölçeğini 0.030'dan 0.045'e çıkarır. Ön kontrolde ve hareket planında aynı
ölçek kullanılır. Kapanma, kaldırma ve yüklü taşıma ayarları korunur.
Rapordaki `grasp_entries` her kolun eşleştirmeden önceki plan süresini gösterir.
Ortak hareket süresini karşılaştırmak için #1 ve üçlü görevde #9'a bakın.
Seçenek açıkken bir kolun ölçek kaydı eksik veya farklıysa ölçüm başarısız sayılır.

### Masa üzerinde hizalama

Gazebo deneyinde `--faster-table-align` sol kolun masa üzerinde nesneyi
hizalama adımının eklem zamanlama katsayısını 0,030'dan 0,045'e çıkarır.
0,060 için `--table-align-060`, 0,080 için `--table-align-080` kullanın.
Üç seçenekten yalnızca birini seçin. Her görevde `TABLE ALIGN PLAN`
satırındaki katsayı istenen deney değeriyle karşılaştırılır.
Ön kontrol ve yürütmede aynı katsayı kullanılır. Uç nokta hız sınırları
0,10 m/s ve 0,30 rad/s olarak kalır. Son indirme, kavrayıcı açma ve
masa izinleri değişmez. Seçenek kullanılmadığında katsayı 0,030'dur.

`summary.json` içindeki `table_alignments` eşzamanlama öncesi plan sürelerini,
`paired_durations_sim_s` ise iki kol için ortak plan sürelerini gösterir.
Üçlü görevde 7 ve 15 numaralı ortak hareketleri ve toplam süreyi kıyaslayın.
Karşılaştırmada diğer seçenekleri sabit tutun. Uç nokta hız sınırları
nedeniyle katsayıdaki artış plan süresine aynı oranda yansımayabilir.

### Sağ kol taşıma ön planı

Çalışma alanı kökünde `python3 src/fr3_task_interface/scripts/repeat_transit.py --repeat 2 --nvidia`
aynı üçlü profili iki ayrı Gazebo oturumunda çalıştırır. NVIDIA seçeneği
isteğe bağlıdır. Sol kavrama ön planı kapalıdır. Her deneme yeni bir raf
kaydı kullanır ve normal profilin kavrama duruşu önbelleğini paylaşır.
`log/transit_batch_*/results.csv` dosyasında aktarım başarısı ile dokuz
bölümün yeniden hesaplanmadan doğrulanması ayrı sütunlardadır. Aktarım
veya ölçüm başarısız olursa seri durur.

Sabit Gazebo kuyruğunda `--preview-transit` doğrudan rotası etkin olan
nesneler için kaldırma sırasında ayrı bir sahnede taşıma taslağı hesaplar.
Kaldırmadan sonra güncel sahnede aynı dönüş seçilirse yalnızca 2, 4 ve 5
numaralı bölümler yeniden kontrol edilerek provaya alınabilir. Uyuşmayan
bölümler tekrar hesaplanır. İlk yükselme, rafa giriş, yerleştirme provası
ve yürütme öncesi fiziksel doğrulamalar korunur. Rapordaki bölüm sayısı
prova aşamasına aittir. Önceki ölçümle karşılaştırırken bekleme dahil raf
süresine ve toplam görev süresine birlikte bakın.

### Sol kavrama yolunu önceden hesaplama

Sabit Gazebo kuyruğunda `--preview-entry` eşli yaklaşma komutuyla beraber
sol kolun raf girişini planlar. İlk görevin tek başına yaklaşması değişmez.
Varışta ölçülen başlangıç, ham yol, zamanlanmış yol ve hedef güncel sahnede
doğrulanır. Uyuşmazlıkta normal planlayıcı devreye girer. Ortak yürütücü
iki kolun yollarını yine birlikte kontrol eder. Raporda çakışma, ortak komutun
başlangıç ve bitiş kayıtlarına göre hesaplanır. Fiziksel hareket ölçümü veya
net süre kazancı olarak yorumlanmamalıdır.

### Sağ kolun ilk dönüşü

Sabit görev kuyruğunda `--reduce-turn-timing --reduce-shelf-timing-points` ile
sağ kolun ilk dönüşünde 25 cm üzerindeki uygun yolların zamanlaması için
her sekizinci nokta ve son nokta kullanılır. Önce tam yol, sonra zamanlanan
yol ve ara örnekleri kontrol edilir. Deneme reddedilirse tam hesap yapılır.
Özet, ön planlama ve yeniden planlama denemelerini birlikte sayar.
Bu süreler başka işlemlerle çakışabilir.

### Tutucu geri bildirimi

Sabit Gazebo kuyruğunda `--adaptive-fingers` iki parmak da hedef aralığındaysa
ve en az 120 ms boyunca en az dört yeni ölçüm ilk değerden 0,05 mm içinde
kalırsa 500 ms beklemeyi erken bitirir. Diğer durumlarda mevcut bekleme ve
son kontroller uygulanır. İki tutucunun beklemeleri aynı ana denk gelebilir.
Raporlanan toplam doğrudan görev süresinden çıkarılamaz.

### İlk temas ölçümü

`profile_pair.py --adaptive-seating` ilk temassız adımda en az 0,55 mm
boşluk hedefler. `--two-step-seating` bu seçeneği etkinleştirir ve yalnızca
1,80–2,03 mm başlangıç boşluğunda hedefi 0,38 mm yapar. İlk hareket en fazla
1,65 mm olur. Sonraki adımlar güncel ölçümle en fazla 0,50 mm ilerler.
İki adım bir hedeftir. Destek doğrulanmazsa mevcut deneme sınırları geçerlidir.
Özet, ilk temasın kaç yerleştirmede ikinci adımda algılandığını gösterir.

### Görev dışındaki nesnelerin veri yükü

Sabit kuyrukta `--lighter-idle --omit-idle-contacts` birlikte kullanıldığında
Gazebo yalnızca görev dışı nesnelerin temas sensörlerini kaldırır. Çarpışma
geometrisi ve konum takibi korunur. Canlı oturumlar ve dolu masa denemeleri
etkilenmez. `profile.json` içindeki `idle_contacts_omitted` listesi beklenen
nesnelerle karşılaştırılır. Etkiyi ölçmek için aynı testi yalnızca
`--omit-idle-contacts` seçeneğini çıkararak tekrarlayın.

Sabit kuyruk ölçümünde `profile_pair.py --lighter-idle` seçeneği, listedeki
hiçbir görevde taşınmayacak nesnelerin Gazebo konum yayınını 100 Hz'den
25 Hz'e düşürür. Bu nesnelerin temas sensörleri Gazebo'da kalır ancak
temas mesajları ROS'a aktarılmaz. Tüm nesnelerin konumları sahne ve masa
kontrollerinde kullanılmaya devam eder. Fizik adımı, kontrolcüler ve
taşınacak nesnelerin yayınları değişmez. Canlı oturumlar kapsam dışıdır.

`profile.json` içinde `idle_pose_25hz` uygulamanın kapsadığı nesneleri
gösterir. Karşılaştırma için aynı görevleri yalnızca bu seçeneği
değiştirerek tekrarlayın. Toplam süreyi RTF ve simülasyon süresiyle
birlikte değerlendirin.

### Masa izni bekleme süresi

Gazebo deneyinde `profile_pair.py --verify fast --adaptive-gate` ile
yaklaşma ve bırakma öncesinde sabit üç saniyelik bekleme yerine yeni
ölçümler beklenir. En az bir gerçek saniye ve 0,6 simülasyon saniyesi
geçmelidir. İki kolun eklem verileri ve tüm nesnelerin pozları güncel
olmalıdır. Hareketsizlik, tutulan nesneler, masa doluluğu ve planlama
sahnesi kontrolleri korunur. Eksik geri bildirim izin vermez.

Üç nesneli deneyde dört `ADAPTIVE GATE WINDOW` kaydı beklenir.
Raporun masa izni bekleme toplamı, servis başlangıcı dahil sol kolun
hazır bildiriminden izni kabul etmesine kadar geçen süredir.
İzin sonrası rota kontrolü ayrıca ölçülür. Karşılaştırma için yalnızca
`--adaptive-gate` seçeneğini kaldırın (ön hazırlık da kapalı olmalı).

### Masaya uzun taşımalarda zamanlama seçimi

`profile_pair.py --adaptive-cross-timing` yalnız sol kolun masaya doğru
30 cm'den uzun taşımasında azaltılmış zamanlama denemesine izin veren
yükseklik farkını 0,1 mm altından 1 mm dahil aralığına genişletir. Açısal
fark yine 0,0001 radyandan küçük olmalıdır. Hedef konum, üç boyutlu yol
toleransı, hız sınırları ve çarpışma kontrolleri değişmez. Azaltılmış aday
reddedilirse hesap tüm noktalarla yeniden yapılır.

`summary.json` içindeki `table_crossings` her gerçek taşımanın başlangıç
ve hedef tutucu yüksekliği farkını, açı farkını ve planlama süresini kaydeder.
`standard` eski koşullarla, `adaptive` yeni aralıkla kabul edilmiş zamanlamadır.
`full` denemenin atlandığını, `fallback` adayın reddedildiğini gösterir.
Karşılaştırma için yalnızca `--adaptive-cross-timing` seçeneğini kaldırın.

### Sağ bilek dönüşünün ön kontrolü

`profile_pair.py --reduce-wrist-timing` standart raf rotasının ön kontrolünde
yaklaşık 90 derecelik dönüşler için TOTG'ye her sekizinci noktayı ve son
noktayı verir. En az 512 nokta ve 10 mm'den kısa tutucu yer değiştirmesi
gerekir. Açısal ilerleme kullanıldığı için sabit konumdaki dönüş de
denetlenebilir. Tam yol kontrol edilir. Adayın ara örnekleri, yönelimi,
konumu veya son pozu kontrolden geçmezse tam zamanlama yeniden hesaplanır.
Hareket komutları ve doğrudan raf rotası bu seçeneği kullanmaz.

`summary.json` içindeki `wrist_attempts` her ön kontrol denemesini gösterir.
Bir görevde birden çok aday denenebilir. 0/0 sonucu uygun dönüşün
ölçülmediği anlamına gelir. Performansı karşılaştırırken diğer seçenekleri
sabit tutun ve sağ kolun zamanlama ve son kontrol süresine bakın.

### Masa hizalamasında zamanlama girdisi

`profile_pair.py --reduce-align-timing` sol kolun masa hizalamasında en az
512 noktalı ve 10 mm'den uzun yollar için TOTG'ye her sekizinci noktayı ve
son noktayı verir. İlk yolun tüm noktaları kontrol edilir. Yeni zamanlamada
ara örneklerin konumu ve yönelimi, eklem payları, çarpışma durumu, son poz
ve tutucu hız sınırları denetlenir. Aday reddedilirse tam yol kullanılır.
Sağ kol ve indirme hareketleri bu seçeneğin kapsamı dışındadır.

`summary.json` içindeki `alignment_attempts` kayıtlarında `execution` gerçek
hareketin planını ön kontrolden, `reduced` azaltılmış girdiyi tam hesaba
dönüşten ayırır. Üçlü deneyde uygulama için üç kayıt beklenir. Süreleri
karşılaştırırken diğer seçenekleri sabit tutun.

### Rota noktalarının bellekte hazırlanması

`profile_pair.py --compact-routes` aynı yol hesabında üretilen noktaları ham
rota için kullanır. Zamanlama bağımsız kopyalarla yapılır. Azaltılmış
zamanlama başarılıysa tüm noktaların ikinci bir kopyası oluşturulmaz.
Görevler veya sahneler arasında yol paylaşılmaz. Kontroller, örnekleme
aralığı ve hız ayarları değişmez.

`summary.json` içindeki `route_profiles` her kol ve görev için tamamlanan
yol hesaplarını, ön kontroller dahil, ayrı ayrı toplar. Yol hesabı ters
kinematiği ve ilk çarpışma kontrollerini de kapsar. İki kol eşzamanlı
çalışabildiğinden bu süreleri birbirine veya rota kontrol sürelerine eklemeyin.
Karşılaştırma için aynı komutu yalnızca `--compact-routes` olmadan tekrarlayın.

### Bırakma izni sürecini önceden başlatma

Sabit kuyrukta `--verify fast --adaptive-gate --prewarm-release-gate`
ile yaklaşma kontrolü başarılı olduktan sonra bırakma kontrolünün ROS
bağlantıları hazırlanır. Sağ kol süreci başarıyla sonlanınca koordinatör
o görevin beklenen sahnesini tek seferde yayımlar. Kontrol süreci ancak
bundan sonra nesne ve eklem verilerini toplamaya başlar. Oturum veya görev
uyuşmazlığında izin verilmez. Hareket hızları ve kontrol süreleri değişmez.

Üçlü koşuda iki `PREWARMED RELEASE GATE` ve dört `ADAPTIVE GATE WINDOW`
kaydı beklenir. Bırakma beklemesini karşılaştırmak için yalnızca
`--prewarm-release-gate` seçeneğini kaldırın.

### Sade Gazebo görünümü

ROS 2 Jazzy ve Gazebo Harmonic kurulumunda aynı ölçüm komutuna
`--gui --light-gui` eklenebilir. NVIDIA seçimi bağımsızdır. Bu seçenek
oturuma özel 800 × 600 pencere ayarı oluşturur, gölgeleri kapatır ve
3B sahne, kamera, oynatma ve zaman göstergesi için gerekli eklentileri
yükler. Kullanıcının kayıtlı pencere ayarları değiştirilmez.

Karşılaştırmada yalnızca `--light-gui` seçeneğini değiştirin. Pencereyi
büyütmeden aynı görevleri tekrarlayın. `profile.json` içindeki
`light_gui_configured` başlatıcının yapılandırmayı hazırladığını gösterir.
Başarılı denemelerin `rtf`, `sim_s` ve `process_s` değerlerini birlikte
karşılaştırın.

### Kavrama girişinde zamanlama

Tek başına veya eşzamanlı çalışan kol boş tutucuyla yaklaşırken zamanlama
başarısız olursa sistem yolun her 8., 4. ve 2. noktasını alarak sırayla
yeniden dener. Başlangıç ve bitiş noktaları korunur. Eklem sıçraması,
doğrusal yoldan sapma ve çarpışma kontrollerini geçemeyen aday elenir.
Hiçbiri geçmezse mevcut parçalı zamanlama kullanılır.

Gazebo'da bu durumu sınamak için yukarıdaki ölçüm komutunun başına
`FR3_TEST_ENTRY_RECOVERY=1` ekleyin. Bu tanılama her iki kolun bağımsız
ve eşzamanlı kavrama girişlerinde ilk hesabı atlar. Normal hız ölçümlerinde
bu değişkeni kullanmayın. `ENTRY TIMING RECOVERED` yeni hesabın kabul
edildiğini, `PRISM TIMING FALLBACK` parçalı yönteme geçildiğini gösterir.
Rapor bu olayları sol ve sağ kol için ayrı sayar.

## Combined transfer profile

From the workspace root with ROS and the matching workspace sourced, run

```bash
python3 src/fr3_task_interface/scripts/overlap_demo.py --bottom-three --combined
```

This runs the prism, cylinder and cube from r3c1, r3c2 and r4c1 to the
same cells on shelf 2. Each session creates a private inventory under
`log/`. The profile enables pipelined pickups, early table access, object
timing, geometry rehearsal, direct approaches and fast verification.
Omit `--combined` to retain the original demo settings.

Add `--nvidia` for the optional WSL graphics probe or `--headless` for
server-only operation. The profile only changes the child environment.
Elapsed wall time includes launch and shutdown. The reported task duration
comes from the queue report. Compare like durations across runs.

## Test

```bash
cd ~/ros2_ws
python3 -m unittest discover -s src/fr3_task_interface/test -v
```
