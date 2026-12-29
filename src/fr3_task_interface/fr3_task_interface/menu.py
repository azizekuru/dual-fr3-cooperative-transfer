"""Turkish terminal menu for planning and Gazebo task execution."""
import argparse
from pathlib import Path

from .inventory import InventoryError, cell_key, parse_cell
from .storage import StateStore
from .objects import CATALOG, describe
from .simulation import run_prepared


def show_inventory(inventory):
    print('\nRAF PLANI — satır 1 en üstte; sütun numaraları simülasyonla aynı.')
    reserved = inventory.reservations()
    for shelf in (1, 2):
        print(f'\nRaf {shelf}                 Sütun 1        Sütun 2')
        for row in range(1, 5):
            labels = []
            for col in (1, 2):
                key = cell_key(shelf, row, col)
                cell = inventory.data['cells'][key]
                label = {'empty': 'BOŞ', 'unknown': 'BELİRSİZ'}.get(cell['state'])
                if cell['state'] == 'occupied':
                    label = inventory.data['objects'][cell['object_id']]['label']
                labels.append(label + (' *' if key in reserved else ''))
            print(f'  Satır {row}               {labels[0]:<15}{labels[1]:<15}')
    print('\n* Bir göreve ayrıldı; hazırlanmış olması taşındığı anlamına gelmez.')
    if inventory.data['needs_reconciliation']:
        print('Aktarım sonucu belirsiz: yeni görev için fiziksel durum doğrulanmalı.')


def show_tasks(inventory):
    tasks = [t for t in inventory.data['tasks'] if t['status'] == 'prepared']
    if not tasks:
        print('Hazır görev yok.')
    for i, task in enumerate(tasks, 1):
        label = inventory.data['objects'][task['object_id']]['label']
        print(f"{i}. {label}: {task['source']} → {task['target']}  [{task['id']}]")
    return tasks


def show_objects(inventory):
    print('Raf planındaki nesne tanımları')
    for key, cell in inventory.data['cells'].items():
        if cell['state'] == 'occupied':
            print(f"{key}: {describe(inventory.data['objects'][cell['object_id']])}")


def prepare(store, source, target):
    src, dst = parse_cell(source, 1), parse_cell(target, 2)
    task = store.update(lambda inventory: inventory.prepare(src, dst))
    print(f"Görev hazırlandı: {src} → {dst}\nGörev kimliği: {task['id']}")
    print('Robot çalıştırılmadı; doluluk değişmedi.')


def interactive(store, *, headless=False, reuse_shelf_route=False, reduce_table_timing_points=False):
    print('RAF GÖREVLERİ — bilinen nesnelerle Gazebo simülasyonu')
    print('Raf kaydı, hazırlanan görevleri ve tamamlanan Gazebo aktarım sonuçlarını gösterir.')
    if reduce_table_timing_points:
        print('Sol kolun masa taşıma zamanlama deneyi açık.')
    while True:
        print('\n1 Raf planı | 2 Görev hazırla | 3 Hazır görevler | 4 Görev iptal | 5 Dışa aktar')
        print('6 Nesne bilgileri | 7 Nesne tanımı değiştir | 8 Tek görev çalıştır | 9 Sırayla çalıştır')
        print(f"10 Raf yolunu yeniden kullan ({'açık' if reuse_shelf_route else 'kapalı'})"
              " | 11 Hazır görevleri koordineli çalıştır | 0 Çık")
        try:
            choice = input('Seçim: ').strip()
            if choice == '0':
                return
            if choice == '1':
                show_inventory(store.read())
            elif choice == '2':
                source = input('Raf 1 kaynak bölme (ör. r3c1): ')
                target = input('Raf 2 hedef bölme (ör. r2c2): ')
                prepare(store, source, target)
            elif choice == '3':
                show_tasks(store.read())
            elif choice == '4':
                tasks = show_tasks(store.read())
                if not tasks:
                    continue
                print('Vazgeçmek için hiçbir şey yazmadan Enter’a bas.')
                selection = input('İptal edilecek görev numarası: ').strip()
                if not selection:
                    continue
                if not selection.isdigit() or not 1 <= int(selection) <= len(tasks):
                    raise InventoryError('Listedeki bir görev numarasını gir.')
                task_id = tasks[int(selection) - 1]['id']
                store.update(lambda inventory: inventory.cancel(task_id))
                print('Görev iptal edildi; bölmeler serbest bırakıldı.')
            elif choice == '5':
                default = store.path.with_name('requests.json')
                print(f'Varsayılan kayıt yeri: {default}')
                path = input('Buraya kaydetmek için Enter; farklı yer için .json ile biten dosya yolu: ').strip()
                destination = Path(path).expanduser().resolve() if path else default
                count = store.export_requests(destination)
                print(f'{count} hazır görev kaydedildi: {destination}')
                print('Robot çalıştırılmadı.')
            elif choice == '6':
                show_objects(store.read())
            elif choice == '7':
                print('Yalnızca raf planındaki tanım değişir; simülasyondaki nesne değişmez.')
                cell = parse_cell(input('Raf 1 bölme (ör. r1c2): '), 1)
                keys = list(CATALOG)
                for i, key in enumerate(keys, 1):
                    print(f'{i}. {describe(CATALOG[key])}')
                selection = input('Nesne numarası (vazgeçmek için Enter): ').strip()
                if not selection:
                    continue
                if not selection.isdigit() or not 1 <= int(selection) <= len(keys):
                    raise InventoryError('Listedeki bir nesne numarasını gir.')
                store.update(lambda inventory: inventory.set_object_definition(cell, keys[int(selection) - 1]))
                print('Raf planındaki nesne tanımı güncellendi; robot çalıştırılmadı.')
            elif choice == '8':
                tasks = show_tasks(store.read())
                if not tasks:
                    continue
                selection = input('Çalıştırılacak görev numarası (vazgeçmek için Enter): ').strip()
                if not selection:
                    continue
                if not selection.isdigit() or not 1 <= int(selection) <= len(tasks):
                    raise InventoryError('Listedeki bir görev numarasını gir.')
                run_prepared(store, tasks[int(selection) - 1]['id'], headless=headless,
                             reuse_shelf_route=reuse_shelf_route,
                             reduce_table_timing_points=reduce_table_timing_points)
            elif choice == '9':
                run_prepared(store, headless=headless, reuse_shelf_route=reuse_shelf_route,
                             reduce_table_timing_points=reduce_table_timing_points)
            elif choice == '10':
                reuse_shelf_route = not reuse_shelf_route
            elif choice == '11':
                tasks = show_tasks(store.read())
                if len(tasks) < 2:
                    print('Koordineli çalışma için 2 ile en az iki görev hazırla. Tek görev için 8’i seç.')
                    continue
                print('Sağ kol nesneyi taşırken sol kol sıradaki nesneyi alır. Masa erişimi sırayla yapılır.')
                run_prepared(store, headless=headless, reuse_shelf_route=reuse_shelf_route,
                             reduce_table_timing_points=reduce_table_timing_points,
                             overlap=True, pipeline=True, early_table=True)
                show_inventory(store.read())
            else:
                print('0–11 arasında bir seçim yap.')
        except (InventoryError, OSError) as error:
            print(f'İşlem yapılmadı: {error}')


def main(argv=None):
    parser = argparse.ArgumentParser(description='Raf 1 → raf 2 görev hazırlığı ve Gazebo simülasyonu.')
    parser.add_argument('--state', type=Path,
                        default=Path.home() / '.local/share/fr3_task_interface/state.json')
    parser.add_argument('--profile', choices=['cubes', 'mixed'],
                        help='yalnızca yeni kayıt için başlangıç nesne dağılımı')
    parser.add_argument('--headless', action='store_true', help='Gazebo penceresi açmadan çalıştır')
    parser.add_argument('--reuse-shelf-route', action='store_true',
                        help='sağ kolun denetlenmiş raf yörüngesini yeniden kullan')
    parser.add_argument('--reduce-table-timing-points', action='store_true',
                        help='sol kolun düz yatay masa taşıma yolu için deneysel zamanlamayı aç')
    parser.add_argument('--overlap', action='store_true',
                        help='--run-all ile sıradaki raf alımını masadan alımla eşleştir')
    parser.add_argument('--pipeline', action='store_true',
                        help='--overlap ile sağ kol rafa giderken sol kolu masa önüne taşı (prizma, silindir, küp)')
    parser.add_argument('--early-table', action='store_true',
                        help='sağ kol rafa indirirken doğrulanmış boş masaya yaklaş')
    parser.add_argument('--faster-shelf-transit', action='store_true',
                        help='--run-all ile sağ kolun raf önüne taşıma hızını deneysel olarak artır')
    parser.add_argument('--verify', choices=('full', 'fast'), default='full',
                        help='--run-all için gözlem süresi (varsayılan full)')
    parser.add_argument('--paired-direct', action='store_true',
                        help='Seçili doğrudan raf rotasını eşzamanlı taşımada da dene')
    parser.add_argument('--direct-prism', action='store_true',
                        help='--run-all ile dikdörtgen prizma için doğrudan raf yaklaşımını dene')
    parser.add_argument('--direct-cylinder', action='store_true',
                        help='--run-all ile bağımsız silindir taşımasında doğrudan raf yaklaşımını dene')
    parser.add_argument('--direct-cube', action='store_true',
                        help='--run-all ile bağımsız küp taşımasında doğrudan raf yaklaşımını dene')
    carry = parser.add_mutually_exclusive_group()
    carry.add_argument('--carry-scale-10', action='store_true',
                       help='Gazebo taşıma ölçeği 0,10 ve sınırlar 0,25 m/s, 0,65 rad/s')
    carry.add_argument('--carry-stage2', action='store_true',
                       help='Gazebo taşıma ölçeği 0,08 ve sınırlar 0,25 m/s, 0,65 rad/s')
    carry.add_argument('--carry-stage3', action='store_true',
                       help='Gazebo taşıma ölçeği 0,12 ve sınırlar 0,30 m/s, 0,80 rad/s')
    carry.add_argument('--faster-carry', action='store_true',
                        help='--run-all ile taşıma sınırlarını 0,15 m/s ve 0,40 rad/s yap')
    parser.add_argument('--speed-stage1', action='store_true',
                        help='--run-all ile boş kol hız/ivme ölçeği %%45/%%30, raf taşıma ölçeği %%6')
    parser.add_argument('--faster-free-motion', action='store_true',
                        help='--run-all ile boş kol yaklaşma ve park hareketlerini hızlandır')
    parser.add_argument('--reduce-shelf-timing-points', action='store_true',
                        help='--run-all ile sağ kolun düz raf yolunda zamanlama hesabını azalt')
    action = parser.add_mutually_exclusive_group()
    action.add_argument('--status', action='store_true')
    action.add_argument('--prepare', nargs=2, metavar=('KAYNAK', 'HEDEF'))
    action.add_argument('--list', action='store_true')
    action.add_argument('--cancel', metavar='GOREV_KIMLIGI')
    action.add_argument('--export', type=Path, metavar='JSON_DOSYASI')
    action.add_argument('--run', metavar='GOREV_KIMLIGI')
    action.add_argument('--run-all', action='store_true', help='tüm hazır görevleri tek Gazebo oturumunda çalıştır')
    action.add_argument('--live', action='store_true', help='Gazebo açıkken yeni görev seç')
    args = parser.parse_args(argv)
    if args.faster_shelf_transit and not args.run_all:
        parser.error('--faster-shelf-transit için --run-all gerekiyor.')
    if args.verify == 'fast' and not args.run_all:
        parser.error('--verify fast için --run-all gerekiyor.')
    if args.paired_direct and not (args.pipeline and (args.direct_cube or args.direct_cylinder or args.direct_prism)):
        parser.error('--paired-direct için --pipeline ve en az bir doğrudan rota seçeneği gerekiyor.')
    if args.direct_prism and not args.run_all:
        parser.error('--direct-prism için --run-all gerekiyor.')
    if args.direct_cube and not args.run_all:
        parser.error('--direct-cube için --run-all gerekiyor.')
    if args.direct_cylinder and not args.run_all:
        parser.error('--direct-cylinder için --run-all gerekiyor.')
    if args.faster_carry and not args.run_all:
        parser.error('--faster-carry için --run-all gerekiyor.')
    if args.carry_stage3 and not args.run_all:
        parser.error('--carry-stage3 için --run-all gerekiyor.')
    if args.carry_stage2 and not args.run_all:
        parser.error('--carry-stage2 için --run-all gerekiyor.')
    if args.carry_scale_10 and not args.run_all:
        parser.error('--carry-scale-10 için --run-all gerekiyor.')
    if args.speed_stage1 and not args.run_all:
        parser.error('--speed-stage1 için --run-all gerekiyor.')
    if args.faster_free_motion and not args.run_all:
        parser.error('--faster-free-motion için --run-all gerekiyor.')
    if args.reduce_shelf_timing_points and not args.run_all:
        parser.error('--reduce-shelf-timing-points için --run-all gerekiyor.')
    if args.early_table and not args.pipeline:
        parser.error('--early-table için --pipeline gerekiyor.')
    if args.pipeline and not args.overlap:
        parser.error('--pipeline için --overlap ve --run-all gerekiyor.')
    if args.overlap and not args.run_all:
        parser.error('--overlap seçeneği --run-all ile kullanılır.')
    store = StateStore(args.state, initial_profile=args.profile)
    try:
        if args.status:
            show_inventory(store.read())
        elif args.prepare:
            prepare(store, *args.prepare)
        elif args.list:
            show_tasks(store.read())
        elif args.cancel:
            store.update(lambda inventory: inventory.cancel(args.cancel))
            print('Görev iptal edildi.')
        elif args.export:
            count = store.export_requests(args.export)
            print(f'{count} hazır görev kaydedildi: {args.export.expanduser().resolve()}')
        elif args.live:
            from .live import run_live
            run_live(store, show_inventory, headless=args.headless,
                     reuse_shelf_route=args.reuse_shelf_route,
                     reduce_table_timing_points=args.reduce_table_timing_points)
        elif args.run or args.run_all:
            run_prepared(store, args.run, headless=args.headless, reuse_shelf_route=args.reuse_shelf_route,
                         reduce_table_timing_points=args.reduce_table_timing_points, overlap=args.overlap,
                         pipeline=args.pipeline, early_table=args.early_table,
                         faster_shelf_transit=args.faster_shelf_transit,
                         reduce_shelf_timing_points=args.reduce_shelf_timing_points,
                         faster_free_motion=args.faster_free_motion, verify=args.verify,
                         speed_stage1=args.speed_stage1, faster_carry=args.faster_carry,
                         carry_stage3=args.carry_stage3,
                         carry_stage2=args.carry_stage2,
                         carry_scale_10=args.carry_scale_10,
                         direct_cube=args.direct_cube, direct_cylinder=args.direct_cylinder,
                         paired_direct=args.paired_direct, direct_prism=args.direct_prism)
        else:
            store.read()
            interactive(store, headless=args.headless, reuse_shelf_route=args.reuse_shelf_route,
                        reduce_table_timing_points=args.reduce_table_timing_points)
    except (InventoryError, OSError) as error:
        print(f'İşlem yapılmadı: {error}')
        return 2
    except (KeyboardInterrupt, EOFError):
        print('\nÇıkıldı. Kaydedilmiş görevler korunuyor.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
