"""Read-only logical queue replay. Does not start Gazebo or move a robot."""
import argparse
import json
from pathlib import Path
from .inventory import CELLS, Inventory, InventoryError
from .pipeline import logical_replay, PipelineError


def main():
    parser = argparse.ArgumentParser(description='Görev kuyruğu mantık kontrolü; robot çalıştırılmaz.')
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--state', type=Path, help='Mevcut raf kaydı; yalnızca okunur')
    source.add_argument('--demo-count', type=int, choices=range(1, 9), metavar='1..8')
    parser.add_argument('--out', type=Path, required=True, help='Yeni rapor dosyası; mevcut dosya korunur')
    args = parser.parse_args()
    try:
        destination = args.out.expanduser().resolve()
        if destination.suffix != '.json':
            raise PipelineError('Rapor yolu .json ile bitmeli.')
        if args.state:
            source_path = args.state.expanduser().resolve()
            if destination == source_path:
                raise PipelineError('Rapor raf kaydının üzerine yazılamaz.')
            data = json.loads(source_path.read_text(encoding='utf-8'))
        else:
            inventory = Inventory()
            for source_cell, target_cell in zip(CELLS[:args.demo_count], CELLS[8:8+args.demo_count]):
                inventory.prepare(source_cell, target_cell)
            data = inventory.data
        report = logical_replay(data)
        destination.parent.mkdir(parents=True, exist_ok=True)
        with destination.open('x', encoding='utf-8') as stream:
            json.dump(report, stream, indent=2, ensure_ascii=False)
        print('YALNIZCA KUYRUK MANTIĞI — robot bağlantısı kapalı; fiziksel aktarım testi yapılmadı.')
        print(f"Görev: {report['task_count']}; tamamlanan mantıksal görev: "
              f"{sum(t['status'] == 'succeeded' for t in report['final']['tasks'])}")
        print(f"İki kolun aşamalarının örtüştüğü mantıksal plan: {report['overlap_in_logical_schedule']}")
        print(f'Rapor: {destination}')
        print('Canlı raf kaydı değiştirilmedi. Eşzamanlı robot hareketleri henüz doğrulanmadı.')
    except (OSError, ValueError, InventoryError, PipelineError) as error:
        parser.exit(1, f'İşlem yapılmadı: {error}\n')


if __name__ == '__main__':
    main()
