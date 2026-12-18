# Görev kuyruğu ve iki kol koordinasyonu

`Pipeline` sınıfı kuyruk mantığını uygular; bu sınıfın ROS/Gazebo hareket
bağlantısı henüz yoktur. Ayrı `fr3_object_pick_test` paketi aynı oturumda
sıralı fiziksel aktarımı sınar; bu, eşzamanlı kuyruk yürütücüsü değildir.
`queue_check` bir mantık tekrar oynatımıdır. Verilen başarı kanıtlarını örnek
olarak üretir; gerçek sensör veya çarpışma denetimi yerine geçmez. Çıktıdaki
`physical_transfer_validated=false` ve `motion_connected=false` korunur.
Zaman tasarrufu, fiziksel başarı oranı veya eşzamanlı robot hareketi iddia edilmez.

## Kuyruk çalışma şekli

Görev sayısı ikiye sabitlenmez. Mevcut 8 kaynak bölmesindeki hazırlanmış
görevlerin tamamı giriş sırasıyla işlenir. Her nesne kendi kimliğiyle
kaynak → sol el → ortak masa → sağ el → hedef aşamalarından geçer.
En fazla bir nesne masada bekler; iki kol farklı nesneler tutabilir.
Sağ kol masadan alırken sol kol sıradaki kaynaktan alabilir. Sağ kol
hedefe taşırken sol kol, masa boş ve ortak alan serbestse masaya bırakabilir.
Son görev tamamlanınca iki kol için ayrı park önerisi üretilir; ikisi de
doğrulanmadan kuyruk bitmiş sayılmaz. Boş kuyruk hareket istemez.

| Aşama | Kaynak / hedef güncellemesi için gereken kanıt |
| --- | --- |
| Sol kol kaynaktan alır | Kavrama ve kaldırma doğrulanır; sonra kaynak boş sayılır. |
| Sol kol masaya bırakır | Destek, bırakma ve ortak alandan çıkış doğrulanır; sonra masa dolu sayılır. |
| Sağ kol masadan alır | Kavrama, kaldırma ve ortak alandan çıkış doğrulanır; sonra masa boş sayılır. |
| Sağ kol hedefe bırakır | Destek, bırakma ve geri çekilme doğrulanır; sonra hedef dolu sayılır. |
| Park | Kolun park hareketi doğrulanır. |

Ortak alana aynı anda yalnızca bir masa aşaması ayrılabilir. Bu bölge
kilidi robot çarpışma denetimi değildir. Her öneri için `motion_check`
verilmelidir; eksik veya olumsuz denetim hareket aşamasını başlatmaz.
Denetime diğer kolun aktif aşaması, nesne kimliği/boyutları ve kuyruk
sürümü de gönderilir. Fiziksel bağdaştırıcı iki kolun zamanlanmış yollarını,
taşınan nesneleri ve çevreyi birlikte kontrol etmelidir.

Olaylar oturum kimliği ve tekil işlem numarasıyla eşleşir. Eski/tekrarlanan
tamamlanma veya eski öneri durumu değiştiremez. Durum geçişleri kilitle
serileştirilir. Hata/eksik fiziksel kanıtta yeni öneriler durur; aktif
kollar için durdurma gereksinimi bildirilir ve belirsiz konumlar işaretlenir.
Model kendisi robotu durdurmaz: gelecekteki yürütücü iptal/durdurma
komutlarını uygulayıp gerçek durumu yeniden doğrulamak zorundadır.

## Mevcut menü ile ilişki

`--state` mevcut `Inventory` kaydının yalnızca hazırlanmış görevlerini okur.
Çalışan veya yeniden fiziksel doğrulama isteyen bir kayıt kabul edilmez.
Canlı raf dosyası güncellenmez; rapor başka, yeni bir JSON dosyasına yazılır.
Menünün tek çalışan görev sınırlaması kaldırılmadı. Kuyruk görüntüsü ayrı
şemadır; eski `Inventory` dosyasının yerine konulamaz veya fiziksel
başarı kaydı olarak kullanılmaz. Yeniden başlatılmış bir süreç rapordan
sessizce fiziksel aktarımı sürdürmez.

## Fiziksel bağlantı için kalan işler

1. Test paketine nesneye özel kimlik, poz/temas akışı ve MoveIt nesnesi
   bağlantısı eklendi. Eski `target_box` ve `prism_queue_01` ile ayrı
   fiziksel tam aktarım koşuları geçti; ROS kontrolünde iki akışın
   karışmadığı sınandı. İki farklı prizma aynı Gazebo sahnesinde birlikte
   başlatılıp sıralı olarak aktarıldı. Bekleyen ve yerleştirilmiş nesneler
   planlama sahnesinde korundu. Aynı kodu iki kez
   başlatmak eşzamanlı güvenli aktarım anlamına gelmez.
2. `coordinated_parking:=true` ile sıralı deneyde park hareketi ayrı
   `prism_left_park` sürecine taşındı. Sağ süreçte sol kol hareketi kod
   düzeyinde engellenir; başlangıçta sol kolun yedi eklemi için güncel,
   hareketsiz park duruşu kanıtı aranır. Eski akış varsayılan olarak korunur.
   İki görevlik fiziksel regresyon ve kol komutu denetimi
   `log/prism_queue_coordinator_01/validation.json` içinde geçti.
   `staged_left:=true` ile sol kol raf çıkışında aynı süreç içinde bekler;
   kavrama izleme sürerken oturum/göreve özel tek kullanımlık servis açılır.
   Sıralı deney koordinatörü bilinen nesnelerin konumlarını, boş ortak
   alanı, doğru sol TCP bağlamasını ve sağ kolun durduğunu doğrulayıp
   masaya devam izni verir. `defer_table_plan:=true` ile kaynak ve masa
   plan kontrolleri de ayrılır: masa doluyken kaynak aşaması bitebilir;
   masa planı ancak izin verildikten sonra hesaplanır. Tek görevli
   `clear_occupied_table` deneyinde sağ kol masadaki ikinci prizmayı
   rafa taşırken sol kol kaynak prizmayı bekleme duruşunda tutar.
   Masa boşluğu, iki nesnenin konumu ve sağ kolun duruşu doğrulandıktan
   sonra sol kol aynı göreve devam eder.
   Sol bekleme/onay aşamasıyla iki görevin tam fiziksel aktarımı 2/2 geçti:
   `log/prism_queue_staged_left_01/validation.json`. Her beklemede 31
   kavrama izleme örneği, iki ayrı oturum/görev servisi ve bekleme sırasında
   sıfır kol yörüngesi kayıttan doğrulandı. Bu yine sıralı deneydir.
3. Aynı Gazebo oturumunda iki prizmanın sıralı aktarımı geçti:
   `log/prism_queue_session_01/validation.json`. Kaynaklar r3c1/r3c2,
   hedefler r3c1/r3c2; diğer bölmeler boştu. Kuyruk uzunluğu kodda ikiyle
   sınırlı değil, ancak daha uzun fiziksel kuyruklar ve dolu komşular henüz
   doğrulanmadı. Sonra ortak alan dışındaki uygun aşamalar örtüştürülmeli.
4. İki kolun eşzamanlı yürütmesi ve zamanlanmış çarpışma denetimi gerçek
   hareketlerle sınanmalı. Denetim onayı yalnızca onaylanan sahne ve aktif
   yollar için geçerli olmalı; değişince yeniden planlama gerekiyor.
5. Sıralı deneyde görevler aynı sahne/oturum ve ayrı nesne kimlikleriyle
   eşleştirilir. Başarı sonrası ayrı çıktı raf kaydı atomik güncellenir;
   girdi dosyası korunur. Bu bağ henüz eşzamanlı koordinatöre taşınmadı.
   Hata ve yeniden başlatmada nesnenin konumu tahminle geri alınmamalı.

## Mantık kontrolü

Yeni paket ayrı `log/pipeline_install` kurulumundadır. 8 görevlik örnek:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
source log/pipeline_install/local_setup.bash
ros2 run fr3_task_interface queue_check --demo-count 8 \
  --out "log/queue_logic_$(date +%Y%m%d_%H%M%S).json"
```

`--demo-count` yerine `--state log/task_interface/state.json` kullanılabilir.
Sadece hazırlanmış görevler işlenir. Hiçbiri yoksa sıfır görev raporlanır.
Gazebo açılmaz, robot hareket etmez. Gerçek hareket bağlantısı tamamlanana
kadar kullanıcıdan yeni fiziksel test istenmez.
