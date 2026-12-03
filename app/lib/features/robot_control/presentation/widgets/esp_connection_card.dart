import 'package:flutter/material.dart';

import '../../../../core/constants/warehouse_constants.dart';
import '../../../../widgets/app_color.dart';
import '../../../../widgets/app_typography.dart';

class EspConnectionCard extends StatelessWidget {
  const EspConnectionCard({
    super.key,
    required this.online,
    required this.message,
    required this.hostController,
    required this.onSelectPresetOctet,
    required this.onHostChanged,
    required this.onRefreshStatus,
  });

  final bool online;
  final String message;
  final TextEditingController hostController;
  final ValueChanged<int> onSelectPresetOctet;
  final ValueChanged<String> onHostChanged;
  final VoidCallback onRefreshStatus;

  @override
  Widget build(BuildContext context) {
    return Container(
      padding: const EdgeInsets.all(18),
      decoration: BoxDecoration(
        color: AppColor.primaryDark,
        borderRadius: BorderRadius.circular(22),
      ),
      child: Column(
        crossAxisAlignment: CrossAxisAlignment.start,
        children: [
          Row(
            children: [
              Container(
                width: 10,
                height: 10,
                decoration: BoxDecoration(
                  color: online ? AppColor.success : AppColor.warning,
                  shape: BoxShape.circle,
                ),
              ),
              const SizedBox(width: 8),
              Text(
                online ? 'ĐANG KẾT NỐI' : 'CHƯA KẾT NỐI',
                style: AppTypography.statusBadgeOnColor,
              ),
              const Spacer(),
              Expanded(
                child: Text(
                  message,
                  maxLines: 2,
                  overflow: TextOverflow.ellipsis,
                  textAlign: TextAlign.end,
                  style: AppTypography.captionSubOnColor,
                ),
              ),
            ],
          ),
          const SizedBox(height: 12),
          Wrap(
            spacing: 8,
            runSpacing: 6,
            children: [
              for (final item in WarehouseConstants.espPresets)
                ActionChip(
                  label: Text(item.$1, style: AppTypography.tinyBold),
                  onPressed: () => onSelectPresetOctet(item.$2),
                ),
            ],
          ),
          const SizedBox(height: 10),
          TextField(
            controller: hostController,
            keyboardType: TextInputType.url,
            style: AppTypography.bodyOnColor,
            onChanged: onHostChanged,
            decoration: InputDecoration(
              labelText: 'Địa chỉ ESP32',
              labelStyle: AppTypography.captionSubOnColor,
              hintText: WarehouseConstants.defaultEspHost,
              hintStyle: AppTypography.captionSubOnColor,
              prefixIcon: const Icon(Icons.wifi, color: AppColor.iconOnColor),
              suffixIcon: IconButton(
                onPressed: onRefreshStatus,
                icon: const Icon(Icons.link, color: AppColor.iconOnColor),
                tooltip: 'Kết nối',
              ),
              enabledBorder: const UnderlineInputBorder(
                borderSide: BorderSide(color: AppColor.textOnColorSecondary),
              ),
              focusedBorder: const UnderlineInputBorder(
                borderSide: BorderSide(color: AppColor.textOnColor),
              ),
            ),
          ),
        ],
      ),
    );
  }
}
