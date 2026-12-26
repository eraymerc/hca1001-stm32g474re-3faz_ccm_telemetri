# 3 faz, CCM + telemetri sürümü: laboratuvar kontrol listesi

Kartta henüz denenmedi. Emülatörde (basit motor modeli) kontrol hesabı eski kodla bit bit aynı; kazanç, sınır ve
açılış sırası değişmedi. Yazılım ile GUI birlikte değişti (V6): **bu klasördeki `python_gui` kullanılmalı.**

**Geri dönüş:** `../hca1001-stm32g474re-3faz` klasöründe `make flash`, sonra o klasörün kendi GUI'si.

**Her adımda DUR ölçütü** (E-STOP, sonra barayı kes): beklenmeyen ses, titreşim ya da koku; herhangi bir fazda 10 A üstü;
GUI'de `Link` kaybı; aşağıda beklenenden farklı bir hata bayrağı; PWM zamanlaması kutusunda `UYGUN` dışında sonuç.

## 1. DC bara KAPALI
1. `make flash`, sonra kartın **beslemesini kesip ver** (CCM kopyası gerçek açılışta denenmeli).
2. GUI'yi bağla: `Device` satırında `HCA1001_3PH_V6` yazmalı, hata olmamalı, offsetler yaklaşık 2048 olmalı.
3. Osiloskop altı gate'te: açılışta hepsi kapalı. Hız 200 rpm, rampa 200 rpm/s, **Start Motor**: hizalamada PWM başlar,
   15 kHz, ölü zaman 2 µs (eskisiyle aynı).
4. **Telemetri** sekmesi, PWM zamanlaması: `Yeniden ölç`, 3 s bekle. `geç kalan` 0, sonuç `UYGUN` olmalı.
   HCA bara yokken devreye girmez, o ölçüm 3. bölümde.
5. Çalışırken GUI kablosunu çek: yaklaşık 1 s içinde gate'ler kapanmalı, geri takınca `LINK_LOST` görünmeli.
6. E-STOP: gate'ler hemen kapanmalı. `OC koruma` AÇIK kalsın.
7. Bütün sinyaller seçili, akış açık: `Dropped frames` artmamalı.

## 2. Düşük gerilim, yüksüz motor (yaklaşık 50 V, kaynak akım sınırı 4 A)
1. **Hız referansını 300 rpm'in altında tut (200 rpm).** Yazılım barayı sabit 310 V kabul ediyor. Modelde 50-200 V
   arasında 200 rpm açık çevrim (I/f) düzgün döndü; 300 rpm'de kapalı çevrime geçerken `OBSERVER_LOST` ile durdu.
2. Start: önce iki hizalama (toplam 2 s, 3 A), sonra yavaş dönüş. Akım tepe değeri 4 A civarında kalmalı.
   **Motorun gerçekten döndüğünü gözle doğrula:** modelde mil kilitliyken de GUI yaklaşık 280 rpm gösterdi, hata vermedi.
3. Stop, tekrar Start, ters yön (-200 rpm), E-STOP. Hepsi eski yazılımdaki gibi olmalı.

## 3. Anma barası, yüksüz motor
1. 200 rpm ile başla, sonra 500 rpm: 300 rpm'de kapalı çevrime geçiş. Modelde 260 V ve 310 V'ta geçiş düzgün.
2. HCA kapalıyken, sonra açıkken PWM zamanlamasını yeniden ölç (akış açık). HCA açıkken beklenen pay yaklaşık
   2100-2300 çevrim, bütçe 5666. `HCA hesaplı` 0'dan büyük olmalı. `Device Status` içindeki ISR en uzun süre
   yaklaşık 23 µs beklenir (sınır 33,3 µs).
3. HCA açıkken ve kapalıyken faz akımlarını FFT ile karşılaştır, sonra yükü kademeli artır.
4. HCA kayıtlarını eski yazılımın kayıtlarıyla karıştırma: eski sürümde ISR süreyi aşıyor olabilir, bu durumda PWM
   yazımı bazen bir adım geç kalmış ve örnek kaçmış olabilir.

## Notlar
- `Core/Inc/main.h` `LOOP_TIMING_MEAS`: 1 = süre ölçümü var (varsayılan), 0 = yok.
- `Core/Inc/hca_lib.h` `HCA_KP_ACTIVE`: 1 = Kp var (varsayılan, tablodaki bütün Kp değerleri sıfırdan farklı). 0 başka bir denetleyicidir.
- CSV sütunları değişti: `seq,window,piece,tick,t_s,<seçili sinyaller>`.
- CubeMX'ten kod üretme. Üretilirse `STM32G474xx_FLASH.ld` içindeki `.ccmram` bölümü ve Makefile'daki `-O2` kaybolabilir.
