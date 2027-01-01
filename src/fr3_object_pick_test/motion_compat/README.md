# Nesne kimliğine bağlı hareket uyumluluk katmanı

Bu dizindeki hareket/takip/temas kaynakları projenin
`3450a7b4f36b913cf4d7d95f99fd1135916cbe7e` referansından alınmıştır.
`reference_sha256.json` değiştirilmeden önceki kaynakların SHA-256 değerlerini
tutar. Referans arşivi ve `src/fr3_cooperative_control` değiştirilmez.

Yerel uyarlama yalnızca test paketindeki `prism_motion` statik kitaplığına
bağlanır. Özel başlıkları önce bu dizinden alınır; diğer paketlerin
derlenmiş hareket kitaplıkları veya başlıkları değiştirilmez.

Değişiklikler:

- `object_id`, `object_pose_topic`, `object_contact_topic` her nesne
  örneği oluşturulurken okunup saklanır. Çalışırken parametre değiştirmek
  o örneğin nesnesini/sensörünü sessizce değiştirmez.
- `target_box` varsayılanında eski poz ve temas konuları aynıdır.
  Yeni kimlikte `/objects/<id>/pose` ve `/objects/<id>/contacts` kullanılır.
- Planlama nesnesi ekleme/silme, bağlama/ayırma ve izinli temas matrisi
  yalnızca bu örneğin nesne kimliğiyle çalışır.
- Sanal taşıma probunun kimliği de nesneye bağlıdır; mevcut bir nesne
  veya bağlı cisimle çakışırsa prob reddedilir.
- Nesne temas mesajları ve yüzeydeki nesne teması model adının tam
  `<id>::` önekiyle eşleşir. `prism_a2`, `prism_a` olarak kabul edilmez.
  Raf/masa üzerindeki robot teması gözlemi diğer nesneler için kapanmaz.
- `BoxTracker::freshStamped()` en yeni pozu Gazebo zaman damgasıyla verir
  (zaman hizalı kayma kontrolü için).
- `scene()` MoveIt `PlanningSceneInterface` yerine `SceneClient` döndürür.
  Aynı çağrılar (`getAttachedObjects`, `applyCollisionObject`,
  `applyAttachedCollisionObject`, `applyPlanningScene`) her istekte en çok
  5 s bekler ve 3 kez dener; cevap yük altında kaybolursa düğüm sonsuza
  kadar takılmaz. Tekrarlanan yazma reddedilirse sahnenin son hali kontrol
  edilir.
- Hareket geometrisi, kuvvetler, sürtünme, hız/ivme ve güvenlik sınırları
  bu kimlik uyarlaması nedeniyle değiştirilmez.

Bu uyarlama tek başına eşzamanlı kol yürütücüsü değildir. İki aktörün
ortak planlama sahnesi ve izinli temas matrisi güncellemeleri koordine
edilmeli; farklı zamanlanmış iki yol birlikte çarpışma denetiminden
geçmelidir. Sağ görevdeki `parkLeft()` henüz tek nesne protokolündedir.
