# Bölmeli raf entegrasyonu ve U iş hücresi (29–30 Kasım 2026)

`compartment-integration` dalı. Temel: `modular-architecture` (c8e57f0). Bu belge bu dalda
yapılan bütün değişiklikleri, nedenlerini, nasıl çalıştırılacağını ve açık kalan konuları özetler.

## Kısaca

- Arkadaşımızın `compartment-transfer-baseline` dalındaki **4×2 bölmeli raf dünyası** bizim taşıma
  algoritmamızla birleştirildi.
- Simülasyondaki **tutuş hataları** bulundu ve düzeltildi.
- Asıl sorunun hücre düzeni olduğu görüldü: her kol için raf ile masa **180°** zıt yöndeydi.
  Hücre **U düzenine** çevrildi: raflar karşılıklı, masa ortada, kollar standlarda yan yana.
  Masadaki aktarma için bir **kaide** eklendi.
- **İki kol artık aynı işi aynı şekilde yapıyor:** önce IK ile en yakın duruş, sonra gerçek
  süresine göre en kısa plan, sonra kısa düz son hareket.
- Kurallar eklendi:
  - Kutunun **aynı yüzü yukarıda** kalır.
  - Kutu **hiçbir durumda eğik tutulmaz**.
  - Kutuyla taşırken **dönme ve doğrusal hız sınırı** uygulanır.
  - Kutusuz yaklaşmalar kutudan **güvenlik payıyla** geçer.
- Sonuç: 16 hücrenin tamamı iki kol için ulaşılabilir. Tam görev (raf → kaide → raf → eve dönüş)
  **~135–150 s** sürüyor; başlangıçta ~165 s'ydi.

## 1. Bölmeli raf dünyası (arkadaşın dalından)

- `config/compartment_shelves.json`: raf ölçüleri ve hücreler.
  - 4 sıra × 2 sütun. Sıra 1 en üst, sütun 1 dünya −x tarafı.
  - Kaldırma payı 0.04 m.
- `launch/compartment_layout.py`:
  - Raf parçalarını, komşu küpleri (raf 1 dolu, raf 2 boş), MoveIt modelini ve Gazebo dünyasını
    üretir.
  - Hedef raf için temas sensörünü kurar. Çarpışma adları `gz sdf -p` çıktısından alınır.
- Komşu küpler planlama modelinde sabit bağlantılar olarak duruyor. Raf, masa ve birbirleriyle
  çarpışma çiftleri SRDF'te kapatıldı. Kapatılmasaydı, tutulan kutuyu da kapsayan tam durum
  kontrolü her duruşu çarpışma sayıyordu.
- Launch: `world_layout:=compartment source_row:= source_col:= target_row:= target_col:=`.
- Bringup'a eklenenler: `robot_description_file` (dışarıdan URDF verme) ve
  `use_sim_time` (robot_state_publisher için).

## 2. Simülasyondaki tutuş (gripper) düzeltmeleri

| Sorun | Neden | Çözüm |
|---|---|---|
| Kutu elde ~2 mm yana kayıyordu | Gazebo URDF'teki parmak mimic kuralını uygulamıyor; ikinci parmak pasifti | `finger_joint2` kendi denetleyicisiyle komut alıyor (`*_gripper_finger2_controller`, `mimic="false"`). Gripper sınıfı iki parmağı birlikte sürüyor |
| İki parmak aktifken kutu iki yöne de kayıyordu | Hedef 18 mm, kutunun yarı genişliği 20 mm. İki parmak da 100 N ile itiyor, kutu aralarında serbest | Kapanma hedefi **19.5 mm** (`kGraspTarget`). Kayma en fazla 0.5 mm |
| Sıkma kuvvetini denemek | – | `finger_effort` launch argümanı (Gazebo parmak kuvvet sınırı, varsayılan 100 N) |

Kutunun parmaklar arasında dönmesi bir **Gazebo/DART temas yapaylığı**. Temas yüzeyi doğru (4 nokta,
100 N), ama el hızlı dönerken ya da yüksek hızdan frenlerken kutu dönebiliyor. Gerçek bir FR3'te bu
hızlarda beklenmez. Bu yüzden kutuyla taşırken hız sınırları konuldu (bölüm 5).

## 3. U iş hücresi (`launch/workcell_layout.py`, `layout:=u_cell`, bölmeli dünyada varsayılan)

```
   sol kol ● (0.40, -0.45)        ● sağ kol (0.40, +0.45)    0.30 m standlarda, ikisi de -x'e bakıyor
 raf 1 ▐▌ ──────── masa ■ (0,0) ──────── ▐▌ raf 2            raf ön yüzleri y = -/+0.85
                   üstü 0.60 m, 0.5 × 0.4 m, ortada 6×6×8 cm kaide
```

- Her kol için raf ile aktarma noktası arasında **~90°** var. Eski düzende 180° idi; her taşımada
  bilek yeniden yapılanıyor, kutu dönüyor ve yollar uzuyordu.
- Standların kütle tanımı var. Kütlesiz bağlantıları Gazebo yok sayıyor; kollar havada görünüyordu.
  Masa ayakları da yeni boyuta göre yerleşiyor.
- Kollar yan yana olduğu için SRDF'teki eski sol–sağ "hiç çarpışmaz" çiftleri yeniden açıldı.
- **Kaide** (`launch/pedestal.py`): `table_link`'in bir parçası. Çarpışma adında
  `table_top_collision` geçtiği için destek ve temas kontrolleri kaideyi de kapsıyor. Masa temas
  sensörünün listesi `gz sdf -p` çıktısından güncelleniyor. Kaide sayesinde iki kol da kutuyu
  **düz yan tutuşla** bırakıp alabiliyor; düz masada elin gövdesi masaya çarpıyordu.
- Ulaşılabilirlik haritasıyla doğrulandı: iki kol için 16 hücrenin tamamı, düz yan tutuşla.

## 4. Hareket mantığı: iki kol için ortak şablon

| Adım | Sol kol (raf 1 → kaide) | Sağ kol (kaide → raf 2) |
|---|---|---|
| Kutusuz yaklaşma | 3 plandan en kısası, kutunun etrafında güvenlik payıyla | aynısı |
| Kavrama | Düz yan tutuş (0°) | Düz yan tutuş, kolların tarafından (−x) ya da kendi tarafından |
| Kutuyla taşıma | Hedef: kaidenin 20/15/10 cm üstü | Hedef: raf bölmesinin önü |
| Hedef el yönü | Kavramadaki elin **sadece dikey eksende** döndürülmüş hali | aynısı |
| Hedef duruş | `ArmMotion::closestIk`: en yakın geçerli IK (tam çarpışma kontrolü, 0.07 rad pay) | aynısı |
| Plan seçimi | 3 plandan **gerçek çalışma süresi** en kısa olanı (`effectiveDuration`) | aynısı |
| Son hareket | Düz iniş (Kartezyen, kontrollü) | Düz giriş ve iniş |
| Bırakma sonrası | El geldiği yönün tersine 12 cm çekilir, park eder | Bölmeden çıkar, **eve (hazır duruşa) döner** |

- Sağ kolun eski rastgele iki aşamalı raf araması (`shelf_approach:=search`) yalnızca yedek. Eskiden
  55 s arama + 40 s yavaş dönüş sürebiliyordu.
- Hiçbir yol bulunamazsa eski yöntemlere düşülüyor, ama "aynı yüz" kuralı yedekler için de geçerli.
- Masaya aktarma modları (`table_transfer`):
  - `pedestal`: U düzeninde varsayılan.
  - `topdown` ve `side`: eski yöntemler.

## 5. Kurallar ve güvenlik

- **Aynı yüz yukarıda** (`keep_up_face`, varsayılan açık):
  - Her kol, aldığı anda yukarı bakan yüzü kaydeder.
  - Kutuyu başka bir yüzüne çevirecek planlar reddedilir.
  - Bıraktıktan sonra kontrol edilir: `UP FACE KEPT`.
- **Eğik tutuş yok:** 20° ve 35° tutuşlar tamamen kaldırıldı; yedeklerde de yok.
- **Kutuyla hız sınırları:**
  - Elin dönme hızı en fazla 0.8 rad/s (`carry_angular_velocity`).
  - Doğrusal hızı en fazla 0.30 m/s (`carry_linear_velocity`).
  - Aşan planın zamanlaması uzatılır, yol değişmez.
- **Kutusuz yaklaşmada güvenlik payı** (`approach_box_padding`, 2.5 cm): plan, kutu her yönde
  büyütülmüş olarak yapılır. Sağ kolun kutuya en yakın geçişi 2.6–11 mm'den **44–56 mm**'ye çıktı;
  daha önce bir kez kola sürtünmüştü.
- **Sahipsiz simülasyon kontrolü:** launch başlarken çalışan bir `gz sim` ya da `move_group` varsa,
  hiçbir şey başlatmadan `kill -9 ...` komutunu yazıp durur. Önceki testten kalan Gazebo, yeni testi
  kilitliyordu.

## 6. Hız profilleri (launch argümanı; build gerekmez)

| Ayar | Değer |
|---|---|
| Kutusuz hız / ivme (`free_velocity`, `free_acceleration`) | 0.70 / 0.40 |
| Kutuyla hız / ivme (`carry_velocity`, `carry_acceleration`) | 0.30 / 0.10 |
| Kutuyla dönme / doğrusal hız sınırı | 0.8 rad/s / 0.30 m/s |
| Kontrol beklemeleri (`verify`) | `fast` varsayılan (×0.2) |

## 7. Teşhis logları

| Log | Ne gösterir |
|---|---|
| `GRIP DIAG`, `CONTACT DIAG` | Kutunun eldeki kayması ve dönmesi, parmak açıklıkları ve kuvvetleri, temas noktaları |
| `CARRY TRACE` | Taşıma sırasında açı, kayma ve elin hızı (100 ms'de bir) |
| `CARRY SPEED LIMIT` | Planın hız sınırı yüzünden ne kadar yavaşlatıldığı |
| `... IK:` | Kaç geçerli duruş bulundu; geçersizlerin sebebi (eklem payı / çarpışma) |
| `... APPROACH CLEARANCE` | Yaklaşma planının çevreye en yakın mesafesi ve parça çifti |
| `FINE PATH STOP` | İnce yol neden yarıda kaldı: IK, eklem payı (hangi eklem), çarpışma, sıçrama; Jacobian'ın en küçük tekil değeri |
| `TABLE SUPPORT DIAG` | Kaide desteği doğrulanamazsa sebebi |
| `UP FACE ...` | Kutunun yüz kuralı |

## 8. Ulaşılabilirlik haritası aracındaki yenilikler

- Seçenekler: `layout:=u_cell` (+ düzen değerleri), `pedestal_height`, `pedestal_size`,
  `pedestal_only`, `neighbours`, `static_pairs`.
- Kaide hücresi için 4 yönden yan tutuşlar; çıkış kontrolü: kaldırma + yatay geri çekilme.
- **Geçiş ölçütü:** raftaki tutuştan aktarmadaki tutuşa geçerken gereken en küçük eklem değişimi
  (`*.transitions.csv`).

## 9. Çalıştırma

```
ros2 launch fr3_cooperative_control table_handoff_test.launch.py right_stage:=shelf_place \
  single_process:=true headless:=true world_layout:=compartment \
  source_row:=3 source_col:=1 target_row:=3 target_col:=1
```

- Klasik dünya: `world_layout` verilmeden çalıştırılır; U düzeni ve kaide yalnızca bölmeli
  dünyada geçerli.
- Ağ değişikliklerinden etkilenmemek için:
  `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.

## 10. Test sonuçları (Gazebo, headless)

| Durum | Sonuç |
|---|---|
| Başlangıç (klasik dünya, modular-architecture) | ~165 s |
| U düzeni, ilk sürüm | 142–146 s |
| İki kol aynı şablon + hız sınırları | 8/8 geçti, 137–148 s |
| Güvenlik payı | 6/7 geçti (en üst, en alt, orta sıralar, iki sütun), 136–161 s. Kutuya en yakın geçiş ≥ 44 mm |

## 11. Bilinen sorunlar ve sonraki adımlar

1. **Raf önündeki IK duruşu bölmeye girişi garanti etmiyor:** ara sıra giriş sırasında eklem 1
   sınıra yaklaşıyor (`FINE PATH STOP ... joint margin 0.049 rad (right_fr3v2_joint1)`). Çözüm:
   her aday duruş için giriş ve iniş yolunu da önceden kontrol edip, geçen en yakın duruşu seçmek.
2. Sağ kolun raf yaklaşımında yeni yol bazen plan bulamıyor ve eski aramaya düşüyor; yine de geçiyor.
3. Nadir başlangıç sorunu: Gazebo açılırken kolun çökmesi (eklem 4 sınırda), ilk plan iptal.
4. Nadir: kaide desteğinin doğrulanamaması (teşhis logu eklendi, tekrar görülmedi).
5. Süreyi kısaltmak için: kaide ve raftaki oturtmayı tek bir temas algılamalı inişe çevirmek; iki
   kolu paralel çalıştırmak (sağ kol, sol kol bırakırken kaidenin yanında bekleyebilir).
6. Kontrollerde Gazebo'nun "mutlak doğru" kutu konumu kullanılıyor (doğrulama aracı). Gerçek
   sistemde parmak açıklığı ve kuvveti ya da kamera gerekir.

## Commit'ler

| Commit | Kapsam |
|---|---|
| `18a5be5` | Bölmeli raf entegrasyonu, tutuş düzeltmeleri, hız profilleri |
| `bedb9e6` | U iş hücresi, kaide, sağ kolun eve dönüşü |
| `a928a0f` | İki kol aynı şablon, "aynı yüz" kuralı, eğik tutuş yok, doğrusal hız sınırı, teşhisler |
| (bu commit) | Yaklaşmada güvenlik payı, sahipsiz simülasyon kontrolü, bu belge |
