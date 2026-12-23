# Prizma aktarımı ve aynı oturumda sıralı görev kuyruğu

## Eşzamanlı kavrama deneyi

### Dolu rafta üç aktarım

```bash
python3 src/fr3_task_interface/scripts/overlap_demo.py --full-rack
```

Bu denemede Raf 1'in sekiz bölmesi dolu, Raf 2 boş başlar. Karma
denemedeki aynı üç nesne aynı sırayla taşınır. Diğer beş nesne
planlama sahnesinde engel olarak kalır. Her deneme için ayrı bir
`log/full_rack_*` klasörü açılır. Penceresiz deneme için `--headless` ekle.

Sekiz aktarım denemesi için `--full-rack` yerine `--all-eight` kullan.
İlk üç görevden sonra r2c2, r4c1, r4c2, r1c1 ve r1c2 sırasıyla aynı
numaralı hedeflere taşınır. `log/eight_overlap_*` altında görev kaydı,
son raf durumu ve 56 ortak hareket kontrol edilir. Bu senaryoda sabit
kalan nesne olmadığı için beş komşuya özel izleme çalışmaz.

Alt sıra geçişini tek başına denemek için:

```bash
python3 src/fr3_task_interface/scripts/overlap_demo.py --lower-pair
```

Bu deneme yeni bir Gazebo oturumunda başlar. Raf 2'nin ikinci ve üçüncü
satırları baştan doludur. İlk dört görev çalıştırılmaz ve başarı sayılmaz.
Raf 1'den r4c1 küpü ve r4c2 prizması karşı raftaki aynı bölmelere gider.
İki aktarım ve sekiz ortak hareket beklenir. Sonuçlar `log/lower_pair_*`
altındadır. Önceki oturumun eklem durumları ve küçük konum sapmaları
yeniden üretilmez.

Sağ kol dördüncü sıra için iniş öncesinde r4c1'de y=0.74 m, r4c2'de
y=0.78 m adayını önce dener. 3 mm adımlı ön tarama yalnızca aday eler.
Kumandaya gönderilecek hareketler ayrıntılı yol, çarpışma, yerleştirme
ve geri çekilme kontrollerinden geçer. Raf konumları değişmez.

`neighbors.json` ilk ve son sahne doğrulaması arasında seçilmeyen
nesnelerin ölçülen en büyük yer değiştirmesini (`drift_mm`), destek
temaslarını ve veri aralıklarını kaydeder. Beklenen tabla dışında
bir temas, başlangıca göre en az 3 mm hareket veya en az 1 saniyelik
veri kesintisi komşu kontrolünü başarısız kılar. İzleyici sadece
gözlem yapar. Hareketleri durdurmaz. Sonuç, Gazebo'dan alınabilen
örneklerle sınırlıdır. Aktarım sonucu ile komşu kontrolünü ayrı değerlendir.

### Karma nesnelerle deneme

ROS ve çalışma alanı ortamlarını yükledikten sonra çalışma alanının kökünde çalıştır.

```bash
python3 src/fr3_task_interface/scripts/overlap_demo.py --mixed
```

Bu seçenek iki aşamalı masa kontrolünü otomatik açar. Ayrı bir raf kaydında
yalnızca üç kaynak bölme doludur. Sırasıyla r3c1'deki 60 × 40 × 35 mm
prizma, r3c2'deki 40 mm çaplı ve 60 mm yüksekliğindeki silindir,
r2c1'deki 40 mm küp ikinci rafın aynı numaralı bölmelerine taşınır.
Penceresiz çalıştırmak için `--headless` ekle. Deneme kayıtları
`log/mixed_overlap_*` altında tutulur. Kayıtlı kullanıcı görevleri değişmez.

Her görev için masaya yaklaşma ve bırakma yüksekliği o nesnenin ölçülerinden
alınır. Sağ kolun raf girişindeki konumu ise önceki görevin nesnesine göre
kontrol edilir. Bu deneme tek bir sıralamayı sınar. Diğer bölme ve şekil
eşleşmeleri ayrıca sınanmalıdır.

### Taşımayı da eşleştirme

İki aşamalı masa iznini üç prizmayla denemek için aşağıdaki komutu kullan.

```bash
python3 src/fr3_task_interface/scripts/overlap_demo.py --early-table
```

Bu seçenek `--pipeline` davranışını iki ortak hareketle genişletir.
Sağdaki prizmanın raf girişinde, soldakinin masa dışında ve kalan
nesnelerin beklenen yerlerinde olduğu doğrulanır. İki kavrama bağlantısı
ve kolların durduğu kontrol edilir. Sol kol masaya ilerlerken sağ kol
raf içine iner. Sağ kol geri çekilirken sol kol nesneyi bırakma yüzeyinin
20 mm üzerine getirir. Sağdaki yerleştirme ve güncel sahne doğrulanınca
sol kol son inişe geçer. İlk izin raf kaydını değiştirmez.

Hazır kuyrukla kullanmak için `task_menu` komutuna
`--run-all --overlap --pipeline --early-table` ekle. Hareketler hâlâ
eşleştirilir. Bir kol yolunu önce hazırladığında diğerini bekleyebilir.
İki izin için raporlanan süreler bu planlama beklemelerini kapsamaz.

### Masa dışında bekleyen sürüm

Üç prizmayla ayrı bir deneme başlatmak için çalışma alanında ROS ve paket
ortamlarını yükledikten sonra şu komutu çalıştır.

```bash
python3 src/fr3_task_interface/scripts/overlap_demo.py --pipeline
```

Hazırlanmış bir prizma kuyruğunda aynı seçenek `task_menu --run-all --overlap
--pipeline` ile kullanılabilir. Her geçişte dört ortak harekete iki hareket
daha eklenir. Sağ kol rafın önüne ilerlerken sol kol yükünü taşıma yüksekliğine
getirir. Sağ kol bölmeye girerken sol kol nesnenin merkezini masa kenarının
14 cm önüne taşır. Sağ kolun yerleştirmesi, bekleyen nesnenin konumu ve
masanın boş olduğu doğrulanınca sol kol masaya giden son bölümü planlar.
Bu sırada bekleme hâlâ mümkündür. Deneme komutu ortak hareket aşamalarının
süresini ve masa izni bekleme sürelerini ayrı verir. Aşama sürelerine
kontrolcülerin başlatılması ve sonuç bekleme de dahildir.

### Standart eşzamanlı kavrama

En az iki hazır görev içeren ayrı bir raf kaydıyla
`ros2 run fr3_task_interface task_menu --state "$state" --run-all --overlap`
komutunu kullan. Bu seçenek önceden hazırlanmış sırayı kullanır. İlk nesne
masaya bırakılıp sol kol park ettikten sonra sağ kol masadaki nesneye,
sol kol sıradaki raf nesnesine yaklaşır. Ortak yürütücü iki kolun yollarını
aynı süreye getirir ve birleşik sahnede çarpışma kontrolü yapar.

Her ardışık görev çifti için dört hareket eşleştirilir. Bunlar yaklaşma,
kavrama konumuna giriş, kaldırma ve solda raftan çıkış ile sağda taşımanın
bir bölümüdür. `PAIRED PASSED` satırında iki kolda da eklem konumu değişen
örnek sayısı bulunur. Sol kol ikinci nesneyi tutarken sağ kol yerleştirmeyi
bitirir. Masa ve raf kontrolleri geçince sol kol taşıma yolunu yeniden
planlar. Son nesneyi sağ kol tek başına hedefe götürür.

Eşzamanlı aşamada sol kol, önceki nesnenin hedefe ulaştığını varsayan
geçici bir sahnede masaya taşıma ve bırakma yolunu sınar. En fazla üç
uygun kavrama duruşu arasından kaldırma ve masaya geçiş boyunca eklem
sınırlarına en fazla pay bırakanı seçer. Pay 0,10 radyana ulaştığında
arama erken bitebilir. `PAIRED CARRY SELECTED` satırı bu tahmini gösterir.
Masa boşaldığında ölçülen kavramayla yapılan ikinci kontrolde de 0,05
radyan alt sınırı geçerlidir. Uygun yol bulunamazsa taşıma başlatılmaz.

Raporun `mode` alanı `paired_pickups` olur. Başarı için tüm görevlerin ve
son sahnenin doğrulanması gerekir. Deney hata verirse koşu klasöründeki
`report.state.json` ve `report.json` dosyalarını incele. Ana raf kaydı
yalnızca bütün kuyruk başarıyla tamamlandığında güncellenir.

## Aynı Gazebo oturumunda görev kuyruğu

`prism_queue_sequential.launch.py`, hazırlanmış görevleri içeren bir raf
kaydını okuyup görevler bitene kadar sırayla çalıştırır. Görev sayısı ikiyle
sınırlı değildir. Hareket profili, her görevin nesne kaydından seçilir.
40 mm küp, 60 × 40 × 35 mm prizma ve 40 mm çaplı, 60 mm boylu silindir desteklenir.
Kayıttaki dolu bölmelerin tamamı başlangıçta sahneye eklenir ve görev dışındaki
nesneler sahnede engel olarak korunur. İsteğe bağlı `task_id` tek hazır görevi
seçer. `shutdown_on_success:=true` sonuç yazılınca Gazebo oturumunu kapatır.

Her nesnenin kimliği ve sensör akışı ayrıdır. İlk görevden önce ve her
yerleştirmeden sonra bütün nesnelerin fiziksel konumu doğrulanır. Kaynak
ve hedef doluluğu ancak sağ kol bırakma/çekilme aşamasını tamamlayıp bu
doğrulama geçince çıktı kaydına işlenir. Hata veya kesintide kuyruk durur;
yeniden fiziksel kontrol gerektiği kaydedilir.

Girdi raf dosyası değiştirilmez. Yeni `report` dosyasının yanında
`<report-adı>.state.json` oluşur. Mevcut raporun üzerine yazılmaz. Bu çıktı
ayrı deney sahnesine aittir; başka bir açık simülasyonun canlı kaydı değildir.

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
source log/prism_install/local_setup.bash
ros2 launch fr3_object_pick_test prism_queue_sequential.launch.py \
  state:="$HOME/ros2_ws/log/prism_queue_session_01/input.json" \
  report:="$HOME/ros2_ws/log/queue_user_$(date +%Y%m%d_%H%M%S).json"
```

Başarı işareti `SEQUENTIAL QUEUE PASSED: N/N` olur. Ardından simülasyon
incelemek için açık kalır; Ctrl+C ile kapanır. Bu aşamada kollar sırayla
çalışır. Varsayılan davranış sağ kol aşamasının önce sol kolu park ettiği
önceki akışı korur. Eşzamanlı aktarım için aşamaların ayrılması ve iki kolun
yollarının birlikte denetimi ayrıca uygulanmalıdır.

`report.json` içindeki `elapsed_s` kuyruk doğrulamasına kadar geçen duvar
süresidir. `stage_events` içindeki `wall_s`, sol ve sağ aktörlerin, ayrı park
aktörünün ve sahne doğrulamasının başlangıç ile bitişi arasındaki süreyi verir.
Sağ kol logunda `RIGHT SHELF ROUTE RECHECK` taze sahnede yapılan yol provasını,
`RIGHT SHELF LEG TIMING` her raf bacağının planlama ve yürütme duvar süresini
ve planın simülasyon süresini ayrı gösterir.

`reuse_checked_shelf_route:=true` ile sağ kolun kaldırmadan sonra prova ettiği
zamanlanmış raf bacakları saklanır. Her bacak için güncel eklem başlangıcı,
ölçülen nesne konumu, TCP hedefi ve güncel sahnedeki çarpışmalar tekrar
denetlenir. Uygun bacak `RIGHT SHELF LEG REUSED` olarak raporlanır.
Bir bacak kontrolden geçmezse güncel sahnede yeniden planlanır ve
`RIGHT SHELF LEG REPLANNED` yazılır. Varsayılan kip her bacağı yeniden planlar.

`reduce_table_timing_points:=true`, sol kolun uzun ve düz yatay masa taşıma
yolunun zamanlamasına daha az ara nokta verir. Ham yolun tamamı planlamada
denetlenir. Zamanlanan yol, eklem aralıkları arasındaki örnekler dahil,
çarpışma, nesne açıklığı ve Kartezyen sapma kontrollerinden geçer. Bir kontrol
başarısızsa tam nokta dizisiyle zamanlama yeniden denenir. Raf içi kavrama,
masaya iniş ve bırakma bu seçenekten etkilenmez. Hazırlık ve yürütme
planlarının hangi yöntemle zamanlandığı loga yazılır.

`coordinated_parking:=true` seçeneği sol park hareketini ayrı
`prism_left_park` sürecine taşır: sol bırakma → koordinatörün park aşaması →
sağ kavrama/aktarım. Sağ süreç bu modda sol kola hareket gönderemez.
Başlamadan önce yedi sol eklemin park hedefine 0.005 rad içinde olduğunu,
0.01 rad/s altında hızla en az 0.5 saniye durduğunu ve farklı zaman damgalı
en az üç güncel örnek geldiğini kontrol eder. Eksik hız/eklem verisi veya
donmuş veri bu doğrulamayı sağlayamaz. Planlama sahnesinde başlangıç
çarpışması da denetlenir. Bu seçenek de sıralıdır; eşzamanlı hareket izni
vermez. Varsayılan kapalı tutularak önceki doğrulanmış akış korunur.

Bu ayrımın fiziksel regresyonu `log/prism_queue_coordinator_01` içinde 2/2
geçti. Tek Gazebo/MoveIt oturumunda iki görev için de sol bırakma → ayrı
park → sağ aktarım → bütün nesnelerin konum doğrulaması sırası izlendi.
Sağ aşamalar sırasında sol kontrolcüye, park aşamalarında sağ kontrolcüye
yörünge gönderilmediği loglardan denetlendi. Son raf kaydında kaynaklar
boş, hedefler doğru kimlikle doluydu; girdi dosyası değişmedi. Yerleştirme
hataları 0.297/0.302 mm, bırakma kaymaları 0.001/0.003 mm, son eğimler
0.000 dereceydi. Koşu başlatma ve kapanma dahil 818.5 saniye sürdü; bu tek
koşu hızlanma veya genel güvenilirlik oranı kanıtı değildir. Yeniden denemek
için yukarıdaki komuta `coordinated_parking:=true` eklenir.

İlk fiziksel koşu `log/prism_queue_session_01` içinde 2/2 geçti. İki prizma
r3c1/r3c2 kaynaklarından karşı rafın r3c1/r3c2 hedeflerine taşındı. Tek
Gazebo başlangıcı ve aynı oturum kimliği doğrulandı; girdi dosyası değişmedi.
Son kayıtta iki kaynak boş, iki hedef doğru nesne kimliğiyle doluydu.
Yerleştirme hataları 0.299/0.300 mm, bırakma kaymaları 0.002/0.001 mm,
son eğimler 0.000 dereceydi. Bu koşu iki nesne ve boş diğer bölmeler içindir;
sekiz nesneli dolu rafın veya eşzamanlı hareketin doğrulaması değildir.
Saatlerde koşu sırasında sıçrama görüldüğünden süre hız karşılaştırması
olarak kullanılmamalıdır.

## Koordinatör onayını bekleyen sol kol

Sıralı kuyrukta `coordinated_parking:=true staged_left:=true` seçildiğinde
sol kol kaynaktan kavrama, 40 mm kaldırma ve 120 mm raf çıkışından sonra
durur. Aynı süreç, bağlı nesne ve iki parmak temasını izlemeye devam eder;
ara aşamada süreç kapatılıp kavrama bilgisi yeniden oluşturulmaz.

Her görev için oturuma özel, tek kullanımlık bir devam servisi açılır.
Koordinatör üç saniye gözlem yapar, seçilen nesnenin sol TCP'ye bağlı ve
bekleme konumunda olduğunu, diğer nesnelerin doğru raf konumlarında ve
planlama sahnesinde kaldığını, ortak masa alanının boş olduğunu ve sağ
kolun güncel veriye göre hareketsiz olduğunu denetler. Bu sıralı deneyde
başka sağ hareket aşaması aynı anda başlatılmaz. İzin gelince sol kol güncel
sahneden taşıma/bırakma yollarını yeniden planlar. Aynı izin tekrar
kullanılamaz; sonraki görev farklı bir servis kullanır.

İzin 60 saniye içinde gelmezse veya kavrama/konum/temas denetimi bozulursa
görev başarısız olur; parmaklar otomatik açılmaz. Koordinatörün veri kontrolü
başarısız olursa kuyruk kapanır ve çıktı kaydı fiziksel uzlaştırma ister.
Bu seçenek varsayılan kapalıdır ve eşzamanlı yürütme onayı vermez.

`defer_table_plan:=true` (aşamalı sol kol modu ile) ilk plan kontrolünü
raftan kavrama, kaldırma ve raf çıkışıyla sınırlar. Masa güzergâhının
yükselme, taşıma, oturtma ve geri çekilme kontrolleri ancak geçerli izin
geldikten sonra, güncel sahneyle yapılır. Yol bulunamazsa masaya hareket
başlamaz. Bu seçenek kapalıyken ilk kontrol masa güzergâhını da içerir.

`occupied_table_probe:=true`, tek görevli bir deneyde masaya ayrı bir
prizma koyar ve onu hem fiziksel sahnede hem planlamada tutar. Beklenen
sonuç kaynaktan alma ve raf dışına çıkışın tamamlanması, ardından masa
izninin reddedilmesidir. Bu durumda deney kapanır.

`clear_occupied_table:=true` da verilirse doğrulanan bekleme duruşundan
sonra sağ kol masa prizmasını karşı rafın boş bir üçüncü satır bölmesine
taşır. Sol kol bekleme sırasında kavramayı izlemeyi sürdürür. Sağ aşama
tamamlanınca koordinatör iki prizmanın ölçülen konumunu ve sağ kolun
durduğunu doğrular. Ardından sol kola aynı oturum ve görev servisi
üzerinden devam izni verir. İki nesne de doğrulanınca çıktı doluluk
kaydına yazılır. Bu deneyde aynı anda yalnız bir kol yörünge yürütür.

Bütün akış `log/prism_clear_resume_02/validation.json` kaydında geçti.
Masadaki prizma `s2r3c2`, kuyruktaki prizma `s2r3c1` bölmesine taşındı.
Raf yerleştirme hataları sırasıyla 0.300 ve 0.297 mm idi. İzin beklenirken
sağ kola yörünge gönderildi, sol kola gönderilmedi. Girdi değişmedi ve
iki nesnenin kimliği doğru hedeflerde doğrulandı. Tekrar için
`log/prism_deferred_01/input.json` ile `coordinated_parking:=true`,
`staged_left:=true`, `defer_table_plan:=true`, `occupied_table_probe:=true`
ve `clear_occupied_table:=true` kullanılır.

Dolu ve boş masa deneylerinin kayıtları `log/prism_deferred_01` altında.
Dolu masada prizma raf dışında doğrulandı; masa izni, masa planı ve masa
hareketi oluşmadı. Boş masada izin, tam masa plan kontrolü ve hareket
bu sırayla gerçekleşti; tek prizma r3c1'den karşı rafın r3c1 bölmesine
0.299 mm yerleştirme hatasıyla taşındı. Boş masa deneyini çalıştırmak için
aşağıdaki komuta `defer_table_plan:=true` eklenir; doğrulanan tek görevli
girdi `log/prism_deferred_01/input.json` dosyasıdır.

`test_table_gate_policy.py` yanlış/eksik bağlamayı, kayıp engeli, eski veya
hatalı nesne pozunu, dolu ortak alanı ve hareketli/eksik sağ kol verisini
reddeder. `prism_table_gate_latch_check`, sekiz eşzamanlı izin isteğinden
yalnızca birinin kabulünü, kapatılmış göreve geç gelen izinlerin reddini
ve sonraki görevin önceki izni devralmamasını kontrol eder.

Fiziksel koşu `log/prism_queue_staged_left_01` içinde 2/2 geçti: r3c1/r3c2
kaynaklarından karşı rafın r3c1/r3c2 hedeflerine iki farklı prizma taşındı.
Her beklemede 31 kavrama izleme örneği kaydedildi; iki kola da bekleme
aralığında yörünge gönderilmediği loglardan denetlendi. İkinci izin, ilk
nesnenin doğrulanan hedef konumunu esas aldı. Tek Gazebo/MoveIt oturumu,
girdinin değişmediği ve çıktı kaydının doğru olduğu denetlendi.
Son raf yerleştirme hataları 0.297/0.302 mm, bırakma kaymaları
0.001/0.002 mm, son eğimler 0.000 dereceydi. Koşu başlatma/kapanma dahil
858.5 saniye sürdü; bir hızlanma veya genel başarı oranı sonucu değildir.
Diğer bölmeler bu koşuda boştur; eşzamanlı hareket sınanmadı.

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
source log/prism_install/local_setup.bash
ros2 launch fr3_object_pick_test prism_queue_sequential.launch.py \
  state:="$HOME/ros2_ws/log/prism_queue_staged_left_01/input.json" \
  report:="$HOME/ros2_ws/log/staged_queue_user_$(date +%Y%m%d_%H%M%S).json" \
  coordinated_parking:=true staged_left:=true
```

## Silindirin iki kolla raflar arasında aktarılması

`object_profile:=cylinder40 stage:=pick` kaynak rafa dik duran, 40 mm çapında
ve 60 mm yüksekliğinde bir silindir yerleştirir. Gazebo fizik modeli ve
MoveIt çarpışma modeli silindir geometrisi kullanır. Sol kolun parmak
açıklığı 40 mm çapa göre hesaplanır. `stage:=table_place` ile sol kol silindiri
raftan çıkarır, masaya taşır, taban temasını doğrular ve parmaklarını iki
adımda açıp geri çekilir. Test, temasın ve dik duruşun bırakmadan sonra
korunduğunu denetler. `stage:=right_pick` aynı Gazebo oturumunda sağ kolu
başlatır. Sağ kol nesnenin masadaki konumunu ve desteğini yeniden doğrular,
40 mm çapına göre kavrar, 40 mm kaldırır ve üç simülasyon saniyesi tutar.
`stage:=right_shelf_place` sağ kolla hedef rafa girişi, seçilen raf tablasının
temas doğrulamasını, iki adımda açılmayı ve geri çekilmeyi de çalıştırır.
`r3c1` → `r3c1` fiziksel koşusunda sağ kol çekildikten sonra üç simülasyon
saniyesi destek doğrulandı. Yatay hata 0.305 mm, bırakma kayması 0.002 mm,
ölçülen eğim 0.000 dereceydi. Kayıt `log/cylinder_shelf_place_01.log` içinde.
`target_col:=2` ile aynı kaynak `r3c1` bölmesinden karşı rafın `r3c2`
bölmesine aktarım da geçti. Yatay hata, kayma ve eğim aynı hassasiyette
sırasıyla 0.305 mm, 0.002 mm ve 0.000 derece ölçüldü. Kayıt
`log/cylinder_shelf_place_r3c2_01.log` içinde.
`source_col:=2 target_col:=1` ile kaynak `r3c2` bölmesinden hedef `r3c1`
bölmesine aktarım da geçti. Yatay hata 0.303 mm, kayma ve son eğim ölçüm
hassasiyetinde sıfırdı. Kayıt `log/cylinder_r3c2_to_r3c1_01.log` içinde.
Bu koşular tek silindirli sahneleri kapsar. Görev menüsü ve sıralı çalıştırıcı
nesne profilini raf kaydından seçer.

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
source log/prism_install/local_setup.bash
ros2 launch fr3_object_pick_test prism_pick.launch.py \
  object_profile:=cylinder40 stage:=right_shelf_place \
  source_row:=3 source_col:=1 target_row:=3 target_col:=1
```

## Tek nesne deneyinin kapsamı

Bu ayrı deney paketi, `3450a7b` sürümünün ArmMotion, BoxTracker ve
ContactMonitor yardımcılarının paket içindeki `motion_compat` uyarlamasını
kullanır. Ana aktarım paketinin ve referans arşivinin kaynaklarını değiştirmez.
Menüdeki raf kaydını okumaz veya güncellemez. Tek bir 60 x 40 x 35 mm,
50 g prizmayı varsayılan olarak kaynak rafın r3c1 bölmesine koyar; diğer
bölmeler bu deneyde boştur. Bu aşama dolu raftan aktarım doğrulaması değildir.

## Nesne kimliği ve sensör ayrımı

`object_id` varsayılan olarak `target_box` kalır. Bu durumda eski
`/target_box/pose` ve `/placement/box_contacts` bağlantıları korunur.
Başka ad verildiğinde Gazebo modeli, planlama nesnesi, bağlama/ayırma ve
temas izinleri o nesnenin kimliğini kullanır. Poz ve nesne temas konuları
`/objects/<object_id>/pose` ve `/objects/<object_id>/contacts` olur.
Masa ve raf sensörleri paylaşılır, ancak destek teması doğru model
kimliğiyle eşleştirilir. `prism_a2`, `prism_a` sayılmaz.

Kimlik/adresler her hareket/takip örneği oluşturulurken saklanır; parametre
sonradan değiştirilirse sürmekte olan işlem başka nesneye yönelmez.
Ad harfle başlar, en fazla 64 harf/rakam/alt çizgi içerir; robot modelinin
adı kullanılamaz. Modelin `link` ve `col` adları değişmez; model kimliği
benzersiz olduğu için Gazebo isimleri ayrıdır.

`prism_object_binding_check` ROS ile iki ayrı poz/parmak/destek akışını,
yanlış nesneye ait mesajların reddini ve örnek kimliğinin korunmasını
kontrol eder. Bu test Gazebo veya robot hareketi başlatmaz. Beş sahne
testi ayrıca eski konuları, farklı adları ve SDF model adını denetler.
Uyarlama kapsamı [motion_compat/README.md](motion_compat/README.md) içindedir.

Örneğin tek prizma deneyinde ad vermek için `object_id:=prism_queue_01`
eklenir. Bu seçenek birden fazla nesne yaratmaz ve iki kolu eşzamanlı
çalıştırmaz. Henüz sağ görevdeki `parkLeft()` davranışı ayrılmamıştır.
Kuyruk bağdaştırıcısı aynı oturumdaki nesneleri ve ortak sahne güncellemelerini
ayrıca yönetmelidir. Nesne kimliği sınıflarında iki nesnelik sabit sınır yoktur.

Kimlik uyarlamasının fiziksel kontrolü `log/prism_binding_physical_01`
altındadır. İki ayrı Gazebo koşusunda varsayılan `target_box` ve
`prism_queue_01` ile kaynak/hedef r3c1 tam aktarımı geçti. Son XY hataları
0.297 / 0.299 mm, bırakma kaymaları 0.001 / 0.002 mm, eğimler 0.000 derece;
arayüzsüz süreler 428.1 / 430.1 saniyedir. Her iki kolda loglanan kimliğin
beklenen adla eşleşmesi de kontrol edildi. Beş sahne testi, çevrimdışı
zamanlama testi ve ROS veri ayrımı kontrolü geçti. Bu iki koşu aynı
Gazebo oturumunda birden fazla nesne veya eşzamanlı kol hareketi değildir.

## Sınırlar

- Sol kol: yandan yaklaşma, 60 mm kenardan iki parmakla kavrama,
  40 mm dikey kaldırma, üç simülasyon saniyesi tutma. Sağ kol görevi yoktur.
- Varsayılan `stage:=pick` burada durur. `stage:=retreat` seçilirse bu doğrulamadan
  sonra aynı yükseklikte +Y yönünde 120 mm raf çıkışı ve üç simülasyon saniyesi
  daha tutma yapılır. Kavrama duruşu seçilirken kaldırma ve raf çıkışının
  tamamı planlama sahnesinde önceden kontrol edilir.
- `stage:=table_hold`, raf çıkışından sonra önce dışarıda yükselir, ardından
  prizmayı yönelimini koruyarak masa üstündeki bekleme noktasına taşır ve üç
  simülasyon saniyesi tutar. Nokta masa merkezinin robota yakın tarafında,
  ön kenardan 50 mm içeridedir (mevcut U hücresinde X=0, Y=-0.15 m).
  Yükseklik robot açıklamasındaki masa ve yükselti kutularının en üstünden
  hesaplanır: prizmanın altı en yüksek destekten 120 mm yukarıdadır
  (mevcut modelde merkez Z=0.8175 m). Masanın merkezine bu sabit yan
  kavramayla doğrudan gitmek bilek sınırı/tekilliğine yaklaştırdığı için bu
  aşamada yakın taraftaki bekleme noktası kullanılır.
- Masa taşımasının iki hareketi de kavramadan önce kesin prizma modeliyle
  kontrol edilir. Planlanan açıklık, masa/yükselti/raf kutularından en az
  15 mm olmalıdır. Masa izdüşümü üzerindeyken prizma tabanı masa üstünden
  en az 30 mm yüksek tutulur. Tam robot çarpışma ve 0.05 rad eklem payı
  kontrolleri korunur. TCP doğrusal hız sınırı 0.10 m/s, açısal sınırı
  0.30 rad/s olur. Fiziksel izleme sırasında çevre açıklığı 5 mm,
  masa üstü taban açıklığı 10 mm ve diklik hatası 3 derece sınırlarıyla;
  ilk kavramadan başlayan kayma ve temas kontrolleri birlikte uygulanır.
- Hazırlık açıklığı 64 mm; kapanma komutu parmak başına 29.5 mm;
  aynı iki GripperCommand kontrolcüsü ve 20 N efor sınırı.
- Prizma Gazebo'da dinamiktir. Kaynak modelin temas sensörü ve poz yayıncısı
  korunur; atalet tam prizma ölçülerinden hesaplanır. Kaynak kodda küp
  varsayan alt-yüzey ve planlama-nesnesi yardımcıları kullanılmaz.
- Planlama sahnesine bağlama yalnızca çarpışma modelidir. Gazebo'da
  nesne ele sabitlenmez; fiziksel takip ve iki parmak teması ayrıca ölçülür.
- Geçerli destek teması için yalnızca etkin nesne/shelf_1_link çifti başlangıçta
  izinlidir. Prizmanın ölçülen taban aralığı kontrol edilir. Kaldırma yolundaki
  tüm pozlarda nesnenin kaynak merkezden yatay sapması <=1 mm,
  tabanı destekten >=-0.3 mm ve tepesi destekten <140 mm olmak zorundadır.
  Kol/raf ve avuç/nesne çarpışmaları kapatılmaz. Kaldırma sonunda destek
  istisnası kaldırılır ve robotun ölçülen duruşu yeniden kontrol edilir.
- İnce yol noktaları çarpışma, eklem payı ve sıçrama açısından ortak
  yardımcıyla kontrol edilir. Ana TOTG zamanlamasının üç denemesi de başarısız
  olursa bu paketteki `checked_timing.hpp` aynı ham yol için tutucu zamanlama
  dener. Kısa eklem bölümlerinin uç hız ve ivmeleri sıfırdır. Kontrolcünün
  beşinci derece interpolasyonu için tepe hız/ivme süreleri analitik olarak
  sınırlandırılır; aradaki pozlar tekrar çarpışma, eklem payı ve prizma boşluğu
  kontrolünden geçer. TCP'nin düz yoldan sapması 0.05 mm, yönelim sapması
  0.0015 rad sınırını aşamaz. Uygun olmayan bölümler kısaltılır; tek ham
  bölüm de geçmezse hareket reddedilir. Başlangıç ve bitiş eklem konumları
  korunur. Zamanlama başarılı olduktan sonra bitiş hedefi ayrıca kontrol edilir.
- Tutma boyunca taze poz, iki parmak teması, beklenmeyen temas, <=5 mm
  elde kayma ve <=5 derece dönme kontrol edilir. Saat ilerlemezse zaman
  aşımı hata sayılır; duvar saatiyle başarılı tutma sonucu üretilmez.
- Başarı satırı: `PRISM PICK HOLD PASSED`. Başarısızlık satırı:
  `PRISM PICK TEST FAILED`. Sonuçlarda gripper kendiliğinden açılmaz.
  Sonraki deneme için simülasyon kapatılıp yeniden açılır.
- Raf çıkışının tamamlanma satırı `PRISM RETREAT HOLD PASSED` olur.
  Bu aşamada önceki kaldırma başarı satırı tek başına yeterli değildir.
  Çıkışta nesne/raf destek istisnası kapalıdır; nesnenin yüksekliği kaldırılmış
  merkezden en fazla 1 mm sapmalı, X sapması 1 mm altında kalmalı ve Y konumu
  başlangıçtan 0--120 mm koridorunda olmalıdır (uçlarda 1 mm tolerans).
  Fiziksel nesnenin 120 mm hareketi, yatay/ düşey sapması ve yönelimine göre
  hesaplanan arka yüzeyinin yapılandırmadaki raf önünden en az 50 mm çıkmış
  olması ayrıca doğrulanır. Kayma referansı ilk kavramadan itibaren korunur.

## Ayrı derleme ve çalıştırma

Çalışma ağacında başka hareket denemeleri varsa ortak yardımcıları temiz
commit kopyasından derlemek için:

```bash
cd ~/ros2_ws
mkdir -p log/prism_shared_3450a7b
git archive 3450a7b src/fr3_cooperative_control | tar -x -C log/prism_shared_3450a7b
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
colcon --log-base log/prism_build_logs build \
  --base-paths src/fr3_object_pick_test --packages-select fr3_object_pick_test \
  --build-base log/prism_build --install-base log/prism_install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
  -DFR3_CORE_SOURCE_DIR="$PWD/log/prism_shared_3450a7b/src/fr3_cooperative_control" \
  -DFR3_CORE_REVISION=3450a7b
source log/prism_install/local_setup.bash
ros2 launch fr3_object_pick_test prism_pick.launch.py
```

Raf çıkışı dahil deneme için son komut:

```bash
ros2 launch fr3_object_pick_test prism_pick.launch.py stage:=retreat
```

Masa üzerinde elde tutmaya kadar ilerlemek için:

```bash
ros2 launch fr3_object_pick_test prism_pick.launch.py stage:=table_hold
```

Bu aşamanın tamamlanma satırı `PRISM TABLE HOLD PASSED` olur. Hedefte fiziksel
merkez hatası 3 mm altında olmalı ve üç simülasyon saniyesi tutma tamamlanmalıdır.
Gripper kapalı kalır. Önceki kaldırma/raf çıkışı başarı satırları masa aşamasının
tamamlandığı anlamına gelmez.

## Destek üzerinde kontrollü bırakma

```bash
ros2 launch fr3_object_pick_test prism_pick.launch.py stage:=table_place
```

Bu seçenek önceki taşıma ve tutmayı tamamlar, sonra masanın ortasındaki mevcut
yükseltiye yerleştirir (merkez X=0, Y=0, destek Z=0.68 m; prizma merkezi Z=0.6975 m).
Prizma dikey eksen etrafında çevrilebilir; üst yüzü yukarıda, alt yüzü masaya
paralel kalır. Şu an doğrulanan yol saat yönünde 90 derece dönüş kullanır.
Eğilme, el/kol çarpışması, eklem payı veya sıçrama sınırı gevşetilmez.

- Kavramadan önce taşıma, destek üstüne yaklaşma, temas derinliğine kadar
  indirme, açık parmak duruşu ve yatay geri çekilme birlikte kontrol edilir.
  Bu uzun yeni aşamada bütün kontrolleri geçen ilk kavrama duruşu seçilir;
  eski seçeneklerin çoklu duruş seçimi korunur.
- Nesne 20 mm yukarıdaki yaklaşma noktasından 2 mm boşluğa indirilir.
  Parmak hedefi 29.8 mm ile hafifletilir; son indirme adımları en fazla
  0.5 mm ve toplam en fazla on adımdır. Geometrik taban derinliği -0.3 mm
  sınırını aşamaz. Nesne masanın genel yüzeyine değil, tanımlı yükseltinin
  üzerine oturmalıdır. Yalnızca nesne/destek planlama teması izinlidir;
  parmak, el ve kolun masayla/yükseltiyle çarpışmaları açık kalır.
- Açmadan önce hem nesne hem masa temas sensöründen taze, destek yönünde
  temas gerekir. Bir simülasyon saniyesi boyunca bu temas, taban aralığı,
  konum ve 0.5 derece eğim sınırı doğrulanır. Doğrulama olmazsa gripper açılmaz.
- Önce parmak başına 31 mm'ye açılır ve destek bir simülasyon saniyesi daha
  doğrulanır; sonra 40 mm'ye açılır. Planlama nesnesi elden ayrılıp tam
  prizma geometrisiyle dünyaya geri konur. Fiziksel Gazebo nesnesi hiçbir
  aşamada ele sabitlenmez.
- Açık el kendi yaklaşma yönünün tersine 120 mm çekilir. Açılma sonrasında,
  geri çekilirken ve ardından üç simülasyon saniyesi boyunca destek ve
  fiziksel nesne izlenir. En büyük bırakma kayması <2 mm, yatay hedef hatası
  <3 mm, merkez yüksekliği hatası <1 mm ve eğim <1 derece olmalıdır.

Tamamlanma satırı `PRISM TABLE PLACE PASSED` olur; gripper açık ve kol geri
çekilmiş durumda kalır. Önceki `TABLE HOLD` satırı bırakma başarısı değildir.
Bu deney de tek r3c1 prizması içindir; raf planını ve hazırlanmış görevleri değiştirmez.

## Sağ kolla destekten kavrama, kaldırma ve tutma

```bash
ros2 launch fr3_object_pick_test prism_pick.launch.py stage:=right_pick
```

Bu seçenek aynı simülasyonda önce sol kolun `table_place` akışını tamamlar.
Sol görev temiz ve başarılı biterse ayrı `prism_right_pick` düğümü başlar.
Sağ test, taze fiziksel poz ve iki destek sensörüyle bırakılmış prizmayı
doğrular. Sol kol 80 mm yükseltilip çarpışma kontrolünden geçen bir yolla
hazır duruşuna alınır. Bu sırada nesnenin destek ve konum bilgileri izlenir.
Sol görev başarısız olursa veya oturum kapatılıyorsa sağ görev başlatılmaz.

Sağ kolun yaklaşma seçenekleri dört yatay yöndür. Parmak kapanma eksenindeki
genişlik, nesnenin **ölçülen yönelimi** ve gerçek 60 x 40 x 35 mm boyutlarından
hesaplanır. Doğrulanmış yan kavrama genişliği 40 veya 60 mm olmalıdır; eğik
bir nesneyi yanlış açıklıkla kavramaya çalışmak yerine seçenek reddedilir.
Ön yaklaşım gripper açıkken yapılır; komut eforu parmak başına 20 N olarak
kalır. Kapanma hedefi her parmak için yarı genişlikten 0.5 mm içeridedir.
Gerçek parmak açıklıkları ve iki parmak teması ayrıca doğrulanır.

Her aday için giriş ve tam prizma bağlıyken 40 mm dikey kaldırma önceden
kontrol edilir. Serbest yaklaşma planlanırken gerçek şeklin her kenarına
25 mm pay eklenir; sağ parmak/nesne istisnası yalnızca son yaklaşımda açılır.
Sol el, sağ avuç ve kolların çevreyle çarpışma kontrolleri korunur. İnce yollar
0.05 rad eklem payı ve 0.02 rad sıçrama sınırıyla; zamanlama sonrası da
çarpışma ve bitiş hedefi açısından kontrol edilir. Alternatif zamanlama
gerektiğinde aynı doğrulamaları tekrar uygular.

Fiziksel kaldırma 40 +/- 5 mm olmalı, yatay hareket 5 mm altında kalmalıdır.
Kaldırma ve üç simülasyon saniyesi tutma boyunca iki parmak teması, taze
nesne pozu, 5 mm elde kayma, 5 derece elde dönme ve 3 derece diklik sınırları
izlenir. Nesne destekten ayrıldıktan sonra destek teması da beklenmeyen
temas sayılır. Planlama bağlantısı fiziksel nesneyi ele sabitlemez.

Bu aşamanın başarı satırı **`PRISM RIGHT PICK HOLD PASSED`** olur. Önceki
sol kol yerleştirme başarı satırı sağ kol testinin bittiği anlamına gelmez.
Sağ gripper kapalı ve nesne elde kalır. Görev kaydı ve raf doluluğu değişmez.

`prism_timing_check` ayrıca 0 ve 90 derece nesne yönelimlerinde 40/60 mm
kapanma genişliğinin doğru seçildiğini ve doğrulanmamış 45 derece yan
kavramanın reddedildiğini denetler.

## Sağ kolla hedef raf önüne taşıma ve tutma

```bash
ros2 launch fr3_object_pick_test prism_pick.launch.py stage:=right_shelf_hold
```

Varsayılan hedef ikinci rafın r3c1 bölmesidir. Nesne merkezi rafın ön
kenarından 300 mm dışarıda; alt yüzeyi seçilen tablanın 40 mm üstünde
hedeflenir. Mevcut modelde merkez hedefi (-0.1425, 0.55, 0.5425) metredir.
`target_row` ve `target_col` adresinden geometri hesaplanır; diğer bölmeler
ayrı fiziksel doğrulama gerektirir. Eski `right_pick` seçeneği sağ kaldırma
ve tutma sonunda durmaya devam eder.

Yeni aşama için kavrama adayı, giriş ve kaldırmanın yanında bütün raf önüne
taşıma yolunu da geçmelidir. Tam yolu geçen ilk aday seçilir; eski sağ
kavrama seçeneğinin çoklu aday seçimi korunur. Taşıma sırası şöyledir:

1. Masanın üzerinde güvenli geçiş yüksekliğine yükselme.
2. Kavramada doğrulanan yönelimi koruyarak masa sınırının dışındaki ara
   noktaya taşıma. Raf içine giriş yönelimi bu aşamada değiştirilmez.
3. Nesne tamamen masa izdüşümünden uzaktayken seçilen raf yüksekliğine inme.
4. Aynı yükseklikte raf önündeki dış bekleme noktasına ilerleme ve üç
   simülasyon saniyesi tutma.

Prizmanın tam üç boyutu ve yönelimi kullanılır. Planlanan nesne/masa/raf
açıklığı en az 15 mm; masa izdüşümünde nesne tabanı en az 30 mm yüksek
olmalıdır. Nesnenin ön yüzü raf ön kenarına 30 mm'den fazla yaklaşamaz.
Fiziksel izleme sırasında karşılık gelen sınırlar 5 mm çevre açıklığı,
10 mm masa üstü açıklığı ve raf önünde 10 mm'dir. Bütün kol ve bağlı nesne
çarpışmaları, 0.05 rad eklem payı ve ince yoldaki 0.02 rad sıçrama sınırı
korunur. TCP hızları 0.10 m/s ve 0.30 rad/s ile sınırlandırılır. Prizma
üst yüzünü yukarıda tutar; kavrama yönelimi taşıma boyunca korunur.

Kavramadan başlayan aynı kayma/dönme referansı bütün taşıma ve tutma boyunca
korunur. İki parmak teması, taze fiziksel poz, 5 mm kayma ve 5 derece elde
dönme sınırları izlenir. Son merkez hatası 3 mm altında ve fiziksel raf önü
açıklığı 30 mm üzerinde olmalıdır.

Başarı satırı **`PRISM RIGHT SHELF HOLD PASSED`** olur. Bu aşama rafın
dışında, sağ gripper kapalıyken biter; raf doluluk kaydı değişmez.

Yerel doğrulama: `log/prism_right_shelf_hold_03/results.json` içindeki iki
bağımsız başlangıç da geçti. Son merkez hataları 0.513 / 0.518 mm,
sağ eldeki en büyük kaymalar 0.871 / 0.884 mm, raf ön yüz açıklığı
270.008 mm oldu. İkinci koşuda sol girişte doğal TOTG başarısızlığı mevcut
kontrollü alternatifle tamamlandı. Dört geometri testi ve çevrimdışı
zamanlama/kavrama genişliği kontrolü de geçti. Deney tek prizma, kaynak
r3c1 ve hedef r3c1 ile yapıldı; dolu raf çevresinde giriş, rafa bırakma
ve diğer bölmelerin fiziksel doğrulaması bu sonuçlara dahil değildir.

İlk iki yol denemesi güvenli ön kontrolde elendi; bu başarısız kayıtlar
`log/prism_right_shelf_hold_01` ve `_02` altında tutulur. Rafın 120 mm
önündeki hedefte kol/raf çarpışması ve bazı duruşlarda eklem sınırı
görüldüğü için son deney kavrama yönelimini koruyup 300 mm dışarıda durur.
Planlama araması halen uzundur; bu aşama hız iyileştirmesi iddiası taşımaz.

`fr3_task_interface` önceden kurulmuş olmalı; şekil kataloğu bu paketten alınır.
Eski Gazebo/MoveIt oturumu açıkken yeni deney başlatılmaz.
Arayüzsüz test için `headless:=true` eklenir. Varsayılan r3c1 dışındaki
bölmeler ayrı fiziksel doğrulama gerektirir.

## Zamanlama doğrulaması

### Raf tablasına kontrollü bırakma

`stage:=right_shelf_place` raf girişi ve kapalı gripper ile tutma aşamasına
kontrollü indirme, fiziksel destek doğrulaması, iki adımlı açma ve açık
gripper ile 120 mm geri çekilmeyi ekler. `right_shelf_entry` raf içinde
kapalı tutmayla bitmeye devam eder. Seçilen tablanın temas sensörü
`/compartment/shelf2_contacts` üzerinden, nesne sensörüyle birlikte izlenir.
Satır 3 için destek `shelf_2_prototype_1_collision`, üst yüzeyi 0.485 m'dir.

Kavrama seçilmeden önce giriş, 0.1 mm hedef baskısına kadar indirme,
parmak açılma aralığı ve geri çekilme planlanır. Yalnızca nesne/seçilen
raf desteği için planlama temasına izin verilir. Raf linki için nesne
istisnası açıldığında, tam prizma geometrisi ayrıca seçilen destek dışında
her çevre kutusuna karşı denetlenir; dar oturtma koridoru, 3 mm XY, 0.3 mm
tabana girme ve 0.5 derece eğim sınırları korunur. Kol ve parmakların
rafla çarpışmaları için istisna açılmaz.

Gerçekte önce 2 mm taban boşluğuna inilir ve sıkma biraz gevşetilir.
Ardından en fazla 0.5 mm'lik, toplam en çok 12 ince adım uygulanır.
İki sensörün doğru tabla üzerinde taze, destek yönünde temas bildirmesi
ve taban boşluğunun en fazla 0.05 mm olması gerekir. Destek bir simülasyon
saniyesi kesintisiz doğrulanmadan gripper açılmaz. Önce nominal yarı
genişliğin 1 mm fazlasına, sonra parmak başına 40 mm'ye açılır. Arada ve
sonrasında destek tekrar doğrulanır. Geri çekilme boyunca ve ardından
üç simülasyon saniyesi destek, en fazla 2 mm bırakma kayması, 3 mm XY
ve 1 mm merkez yüksekliği hatası izlenir. Son başarı işareti
`PRISM SHELF PLACE PASSED` olur; raf doluluk kaydı değişmez.

Raf bırakma seçeneği önceki fiziksel girişlerden kaydedilmiş iki eklem
duruşunu IK başlangıcı olarak dener. Bunlar doğrudan yürütülen hedefler
değildir: ölçülen yeni pozla IK, sınırlar, bütün yol ve serbest yaklaşma
yeniden kontrol edilir. Geçmezlerse en fazla sekiz farklı duruşluk mevcut
arama devam eder. Bu davranış yalnızca yeni bırakma seçeneğine eklenmiştir.

İlk başarılı fiziksel tam akış: `log/prism_shelf_place_02/run_1.log`.
Tek prizma kaynak r3c1'den masaya, sağ kola ve hedef r3c1 raf tablasına
taşındı. Taban boşluğu 1.9975, 1.4997, 1.0013, 0.5030, 0.0048 ve
-0.0020 mm adımlarıyla kapandı; son adımda iki sensör desteği doğruladı.
Gripper açılıp geri çekildikten sonra yatay hata 0.299 mm, bırakma
kayması 0.002 mm, eğim 0.000 derece, taban boşluğu -0.0009 mm oldu.
Koşunun monoton saatle ölçülen toplamı 418.1 saniyedir. İlk `_01` koşusu
raf dışında kalma koşulunun oturtma planına da uygulanması nedeniyle
ön kontrolde durduruldu; başarılı aktarım olarak sayılmaz. Düzeltme
yalnızca seçilen destek üzerindeki sınırlı oturtma koridorunu açar.

Bu sonuç tek başarılı fiziksel yerleştirme içindir; farklı bölmeler,
dolu komşular veya seri görevler doğrulanmış sayılmaz. Yeniden deneme:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
source log/prism_install/local_setup.bash
timeout --signal=INT --kill-after=20s 900s \
  ros2 launch fr3_object_pick_test prism_pick.launch.py stage:=right_shelf_place
```

### İkinci hedef sütunu: kaynak r3c1 → hedef r3c2

`target_col:=2` için eski alçalma noktaları y=0.65/0.72'de kolun kendi
parçaları arasında çarpışma ve eklem sınırı retleri görüldü. Yalnızca ikinci
hedef sütununda önce y=0.78 alçalmalı iki profil denenir:
(Z=0.7575, dönüş X/Y=0.10/0.25) ve
(Z=0.8175, dönüş X/Y=0.10/0.30). Ardından eski üç profil gelir.
Birinci hedef sütununun profil listesi ve varsayılan hedef değiştirilmedi.
Seçilen güzergâhın kaba aşama kontrolü bu yeni noktayı kabul edecek şekilde
güncellendi; prizmanın tam yönelimli geometrisi için raf önünde en az 30 mm
planlama açıklığı kontrolü aynı kaldı.

`log/prism_shelf_place_r3c2_03/run_1.log` ilk başarılı fiziksel tam akıştır:
r3c2'ye bırakma ve açık elle geri çekilme geçti. Yatay hata 0.300 mm,
bırakma kayması 0.001 mm, eğim 0.000 derece; merkez
(0.14220, 0.88004, 0.50250) m. Destek aynı satırdaki
`shelf_2_prototype_1_collision` tablasından iki sensörle doğrulandı.
Seçilen profil Z=0.7575, dönüş X/Y=0.10/0.25, alçalma Y=0.78 ve
yatay dönüş -90 dereceydi. Arayüzsüz koşu 366.1 saniye sürdü.
`_01` ilk ön kontrolde geometri retleri incelenirken, `_02` yeni profilin
aşama kontrolünü güncellemek için durduruldu; tamamlanmış aktarım
denemeleri olarak sayılmamalıdır. Bu yeni hedef için henüz tek başarılı
fiziksel koşu vardır; diğer satırlara veya dolu raflara genellenmez.

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
source log/prism_install/local_setup.bash
timeout --signal=INT --kill-after=20s 900s \
  ros2 launch fr3_object_pick_test prism_pick.launch.py \
  stage:=right_shelf_place source_row:=3 source_col:=1 target_row:=3 target_col:=2
```

### Raf girişini yalnızca planlama ile inceleme

`stage:=right_shelf_search` masadaki ölçülen prizma pozundan sağ kavrama
adaylarını tam taşıma ve raf giriş yolu ile birlikte sınar. Her dört
yaklaşma yönünde en fazla sekiz farklı IK duruşuna yol denetimi uygulanır;
0.01 rad altında farklılık gösteren tekrar duruşlar atlanır. Her duruşta
üç geçiş profili, rafın içine doğru (+Y) hizalama ve mevcut yönelimi koruma
seçenekleri denenir. Taşıma ve giriş birlikte geçmeden aday kabul edilmez. Kabul
edilen aday olsa dahi bu tanılama seçeneği sağ kolun serbest yaklaşmasını,
kavramasını veya raf girişini uygulamaz; nesne masada destekli kalır.
Başarı işareti `PRISM SHELF SEARCH COMPLETE` yalnızca planlama sonucudur.
Sınırlı aramanın başarısızlığı genel erişilmezlik anlamına gelmez.

Önceki sabit güzergâh araması `log/prism_shelf_search_03/run_1.log` altında kayıtlıdır.
Derleme, dört geometri testi ve çevrimdışı zamanlama testi geçti; tam
taşıma + giriş yolunu geçen kavrama bulunamadı. Sol yerleştirme 0.294 mm
hatayla geçti ve prizma masada kaldı. Sağ kavrama veya raf girişi uygulanmadı.
Önceki `_01` koşusu ayrıntılı tanılama için erken durduruldu; `_02` ve
`_03` sınırlı arama sonuçları başarısızdır. Bunlar fiziksel aktarım başarısı
olarak sayılmamalıdır.

Aramada geometrik yol parçalarının başlangıç hız/ivmeleri sıfırlanır;
önceki parçanın türevleri yeni geometrik başlangıca taşınmaz. Zamanlama
sonrası sınır kontrolü kalır. Zamanlanmış aday geçersizse yalnızca arama
seçeneğinde mevcut tam-yol alternatifi yeniden denetlenir. Bunun ardından
da gerçek çarpışma/eklem payı/yol sürekliliği retleri kaldı. Sonraki çalışma
aynı ara noktanın çevresinde açı denemek yerine geçiş yüksekliği ve ara
konumları da içeren yol araması olmalıdır. Başarılı bir giriş bulunmadan
fiziksel yaklaşma etkinleştirilmez.

Güncel üç geçiş profili (metre):

| Merkez geçiş Z | Dönüş X | Dönüş Y | Alçalma Y |
| --- | --- | --- | --- |
| 0.7575 | 0.10 | 0.25 | 0.65 |
| 0.8175 | 0.10 | 0.30 | 0.65 |
| 0.7575 | 0.05 | 0.35 | 0.72 |

Prizma önce yükselir, dönüş noktasına gider, merkezini koruyarak döner,
seçilen bölmenin X hizasına ve alçalma Y'sine taşınır, masa dışında
alçalır, ardından raf önünden 30 mm içerideki merkez hedefe ilerler.
Bu profiller mevcut U hücresi ve r3c1 deneyi için başlangıç adaylarıdır;
diğer bölmelerde güvenli oldukları varsayılmaz. Bütün yollar gerçek
sahne geometrisiyle yeniden kontrol edilir. `log/prism_shelf_search_04`
ilk profil ve -90 derece dönüşle tam giriş planının geçtiğini kaydeder;
bu koşuda sağ kavrama/raf girişi fiziksel uygulanmamıştır.

`stage:=right_shelf_entry` aynı tam yol aramasından sonra seçilen duruşa
serbest yaklaşmayı, fiziksel kavramayı ve 40 mm kaldırmayı uygular.
Gerçek kavrama sonrası güncellenen bağlı prizmayla bütün yol tekrar
planlanır; ancak bu kontrol geçerse yaklaşma uygulanır. Eski raf dışında
kalma koşulu yalnızca son giriş bacağında, raf önü +34 mm merkez sınırına
kadar açılır. Geometri açıklıkları ve parmak teması/kayma/dönme kontrolleri
korunur. Son hedef raf önünden 30 mm içeride, nesne tabanı seçilen tablanın
40 mm üzerindedir. Üç simülasyon saniyesi tutma ve 3 mm merkez hatası
kontrolünden sonra `PRISM SHELF ENTRY HOLD PASSED` yazılır. Gripper kapalı
kalır; raf tablasına indirme, bırakma ve doluluk güncellemesi uygulanmaz.

Fiziksel doğrulama: `log/prism_shelf_entry_02/run_1.log` içinde giriş ve
üç simülasyon saniyesi tutma geçti. Merkez hatası 0.519 mm, en büyük sağ
el kayması 0.823 mm, dönme 0.068 derece; merkez
(-0.14198, 0.88000, 0.54254) m. Koşunun monoton saatle ölçülen toplamı
384.1 saniyedir. Genişletilmiş, tekrar duruşları ayıklayan aramada ilk
profil ve -90 derece dönüş seçildi; kavrama genişliği 60 mm. Seçilen
ön kavrama eklem açıları `PRISM QUALIFIED PREGRASP JOINTS` satırında
kaydedilir. Bu kayıt bir sonraki aramanın aynı sonucu bulacağını garanti
etmez; başlangıç adayı olarak kullanılsa bile bütün yol yeniden kontrol
edilmelidir. `log/prism_shelf_entry_01` içindeki önceki, yalnızca iki
adayı kontrol eden koşu uygun duruş bulamadı ve sağ kavrama uygulanmadı.

Bu ilk başarılı fiziksel giriş, tek prizma ve kaynak/hedef r3c1 içindir.
Diğer bölmeler, dolu komşular, raf tablasına bırakma ve seri görevler
doğrulanmış sayılmaz. Yeniden denemek için:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
source log/prism_install/local_setup.bash
timeout --signal=INT --kill-after=20s 900s \
  ros2 launch fr3_object_pick_test prism_pick.launch.py stage:=right_shelf_entry
```

`stage:=right_shelf_probe` önce doğrulanan `right_shelf_hold` akışını
tamamlar. Ardından ölçülen sahnenin bağımsız kopyalarında 0, +90, -90 ve
180 derece yatay dönüş ve raf önünden 30 mm içerideki hedefe giriş
planlanır. Bu adayların hiçbirisi robota gönderilmez. Parmaklar kapalı,
prizma rafın dışındaki bekleme noktasında kalır; doluluk kaydı değişmez.

Planlama sırasında tam bağlı prizma, bütün kol/raf çarpışmaları, 0.05 rad
eklem payı, 0.02 rad sıçrama sınırı, dik duruş ve çevre açıklığı korunur.
Yalnızca bu sanal adaylar için raf dışında kalma koşulu kaldırılır;
fiziksel izleyicide aynı koşul korunur. Her yönelim için ACCEPTED/REJECTED
satırı yazılır. `PRISM SHELF PROBE COMPLETE` denetimin bittiğini bildirir;
fiziksel raf girişinin veya yerleştirmenin başarılı olduğu anlamına gelmez.

İlk yerel inceleme (`log/prism_shelf_probe_01/run_1.log`): tutma aşaması
0.520 mm merkez hatası ve 0.847 mm en büyük kaymayla geçti. Giriş adayları
0/4: düz girişte `right_fr3v2_link5` / `shelf_2_link` çarpışması;
+90 derece dönüşte IK devamlılığı, -90 derecede eklem payı/sıçrama,
180 derecede sıçrama sınırı nedeniyle ret. Bu sonuç raf girişinin imkânsız
olduğunu göstermez; yalnızca mevcut bekleme duruşundan sınanan dört yerel
yolun uygun olmadığını gösterir. Sonraki adım giriş yolunu masadaki sağ
kavrama adaylarının ön kontrolüne katmak ve dönüşü geçiş güzergâhında
uygun bir noktada planlamaktır. Eski `right_shelf_hold` davranışı korunur.

Normal kullanımda `force_timing_fallback` kapalıdır. Alternatifin yaklaşma ve
kaldırmada gerçekten çalıştığını sınamak için `force_timing_fallback:=true`
eklenebilir. Bu seçenek yalnızca zamanlama yöntemini seçer; yol ve kavrama
kontrollerini değiştirmez. Logda `forced diagnostic` yazar. Gerçek TOTG
başarısızlığında ise `TOTG retries exhausted` yazar. Her ikisinde de
`PRISM FALLBACK CHECKED` satırından sonra hareket başlayabilir.

`prism_timing_check` çevrimdışı testi aynı gerçek robot modeliyle başlangıç
ve bitişin korunmasını, tepe türev sınırlarını, geçersiz ölçek/sıfır yolun
reddini, yalnızca yolun iç kısmındaki engelin ve gerçek planlama sahnesi
çarpışmasının reddini kontrol eder. Robot açıklaması ve kinematik/eklem
parametreleri bir ROS parametre dosyasıyla verilmelidir.
