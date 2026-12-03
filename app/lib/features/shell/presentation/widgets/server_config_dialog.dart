import 'package:flutter/material.dart';
import 'package:get/get.dart';

import '../../../../core/constants/warehouse_constants.dart';
import '../../../../widgets/app_typography.dart';

class ServerConfigDialog extends StatefulWidget {
  const ServerConfigDialog({
    super.key,
    required this.initialHost,
    required this.initialPort,
  });

  final String initialHost;
  final int initialPort;

  @override
  State<ServerConfigDialog> createState() => _ServerConfigDialogState();
}

class _ServerConfigDialogState extends State<ServerConfigDialog> {
  late final TextEditingController _hostController;
  late final TextEditingController _portController;

  @override
  void initState() {
    super.initState();
    _hostController = TextEditingController(text: widget.initialHost);
    _portController = TextEditingController(text: widget.initialPort.toString());
  }

  @override
  void dispose() {
    _hostController.dispose();
    _portController.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    return AlertDialog(
      title: const Text('Kết nối Server Python'),
      content: SingleChildScrollView(
        child: Column(
          mainAxisSize: MainAxisSize.min,
          crossAxisAlignment: CrossAxisAlignment.start,
          children: [
            const Text(
              'Nhập IP máy tính đang chạy server/main.py hoặc bấm Tự tìm LAN.',
              style: AppTypography.bodySmallSub,
            ),
            const SizedBox(height: 10),
            Wrap(
              spacing: 6,
              runSpacing: 6,
              children: WarehouseConstants.serverPresets
                  .map(
                    (p) => ActionChip(
                      label: Text(
                        '${p.$1}: ${p.$2}',
                        style: AppTypography.tinyBold,
                      ),
                      onPressed: () => _hostController.text = p.$2,
                    ),
                  )
                  .toList(),
            ),
            const SizedBox(height: 12),
            TextField(
              controller: _hostController,
              decoration: const InputDecoration(
                labelText: 'Địa chỉ IP Laptop',
                hintText: WarehouseConstants.defaultServerHost,
                border: OutlineInputBorder(),
                isDense: true,
              ),
            ),
            const SizedBox(height: 10),
            TextField(
              controller: _portController,
              keyboardType: TextInputType.number,
              decoration: const InputDecoration(
                labelText: 'Cổng REST API (Port)',
                hintText: '8000',
                border: OutlineInputBorder(),
                isDense: true,
              ),
            ),
          ],
        ),
      ),
      actions: [
        TextButton(
          onPressed: () => Get.back(
            result: (discover: true, host: '', port: widget.initialPort),
          ),
          child: const Text('Tự tìm LAN'),
        ),
        TextButton(
          onPressed: () => Get.back<void>(),
          child: const Text('Đóng'),
        ),
        FilledButton(
          onPressed: () {
            final nextPort =
                int.tryParse(_portController.text.trim()) ?? widget.initialPort;
            Get.back(
              result: (
                discover: false,
                host: _hostController.text.trim(),
                port: nextPort,
              ),
            );
          },
          child: const Text('Kết nối'),
        ),
      ],
    );
  }
}
