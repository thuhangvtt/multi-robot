import 'dart:async';
import 'dart:convert';
import 'dart:io';

import 'package:flutter/foundation.dart';
import 'package:http/http.dart' as http;

import '../constants/warehouse_constants.dart';
import '../models/warehouse_snapshot.dart';

class WarehouseApi {
  WarehouseApi({
    String host = WarehouseConstants.defaultServerHost,
    int port = WarehouseConstants.defaultServerPort,
  })  : _host = host.trim(),
        // Keep public named `port` parameter while encapsulating mutable `_port`.
        // ignore: prefer_initializing_formals
        _port = port;

  String _host;
  int _port;
  final http.Client _client = http.Client();

  String get host => _host;
  int get port => _port;

  void updateEndpoint(
    String host, {
    int port = WarehouseConstants.defaultServerPort,
  }) {
    _host = host.trim();
    _port = port;
  }

  Uri _uri(String path) => Uri.http('$_host:$_port', path);

  Future<Map<String, dynamic>> ping() async {
    final res = await _client
        .get(_uri('/api/ping'))
        .timeout(WarehouseConstants.apiTimeout);
    return _decodeJson(res);
  }

  Future<WarehouseSnapshot> fetchState() async {
    final res = await _client
        .get(_uri('/api/state'))
        .timeout(WarehouseConstants.apiTimeout);
    return WarehouseSnapshot.fromJson(_decodeJson(res));
  }

  Future<Uint8List?> fetchCameraJpeg() async {
    final res = await _client
        .get(_uri('/api/camera.jpg'))
        .timeout(WarehouseConstants.apiTimeout);
    if (res.statusCode == 200) {
      return res.bodyBytes;
    }
    return null;
  }

  Future<Map<String, dynamic>> start({bool? autoDispatch}) => _post(
        '/api/control/start',
        {'auto_dispatch': ?autoDispatch},
      );

  Future<Map<String, dynamic>> pause() => _post('/api/control/pause', {});
  Future<Map<String, dynamic>> resume() => _post('/api/control/resume', {});
  Future<Map<String, dynamic>> estop() => _post('/api/control/estop', {});

  Future<Map<String, dynamic>> setAutoDispatch(bool enabled) =>
      _post('/api/control/mode', {'auto_dispatch': enabled});

  Future<Map<String, dynamic>> createOrder(int palletId, int goalId) =>
      _post('/api/orders', {'pallet_id': palletId, 'goal_id': goalId});

  Future<Map<String, dynamic>> cancelOrder(int palletId) async {
    final res = await _client
        .delete(_uri('/api/orders/$palletId'))
        .timeout(WarehouseConstants.apiTimeout);
    return _decodeJson(res);
  }

  Future<Map<String, dynamic>> setRobotDisabled(int hwId, bool disabled) =>
      _post('/api/robots/$hwId/disable', {'disabled': disabled});

  Future<Map<String, dynamic>> sendManual(
    int hwId, {
    bool? enabled,
    double? v,
    double? w,
    int? action,
  }) =>
      _post('/api/robots/$hwId/manual', {
        'enabled': ?enabled,
        'v': ?v,
        'w': ?w,
        'action': ?action,
      });

  Future<Map<String, dynamic>> _post(
    String path,
    Map<String, dynamic> body,
  ) async {
    final res = await _client
        .post(
          _uri(path),
          headers: const {'Content-Type': 'application/json'},
          body: jsonEncode(body),
        )
        .timeout(WarehouseConstants.apiTimeout);
    return _decodeJson(res);
  }

  Map<String, dynamic> _decodeJson(http.Response res) {
    final decoded = jsonDecode(res.body) as Map<String, dynamic>;
    if (res.statusCode < 200 ||
        res.statusCode >= 300 ||
        decoded['ok'] == false) {
      throw Exception(decoded['error']?.toString() ?? 'HTTP ${res.statusCode}');
    }
    return decoded;
  }

  /// Broadcast UDP discovery packet on port 50555 to find server IP automatically on LAN.
  Future<({String host, int port})?> discoverServer({
    Duration timeout = const Duration(seconds: 2),
  }) async {
    if (kIsWeb) return null;
    RawDatagramSocket? sock;
    try {
      sock = await RawDatagramSocket.bind(InternetAddress.anyIPv4, 0);
      sock.broadcastEnabled = true;
      final completer = Completer<({String host, int port})?>();
      late final StreamSubscription<RawSocketEvent> sub;
      sub = sock.listen((event) {
        if (event == RawSocketEvent.read) {
          final dg = sock?.receive();
          if (dg == null) return;
          try {
            final msg = jsonDecode(utf8.decode(dg.data)) as Map<String, dynamic>;
            if (msg['service'] == WarehouseConstants.discoveryServiceName &&
                !completer.isCompleted) {
              completer.complete((
                host: dg.address.address,
                port: (msg['port'] as num?)?.toInt() ??
                    WarehouseConstants.defaultServerPort,
              ));
            }
          } catch (_) {}
        }
      });

      final probe = utf8.encode(WarehouseConstants.discoveryProbe);
      sock.send(
        probe,
        InternetAddress('255.255.255.255'),
        WarehouseConstants.discoveryUdpPort,
      );
      sock.send(
        probe,
        InternetAddress('127.0.0.1'),
        WarehouseConstants.discoveryUdpPort,
      );
      final found =
          await completer.future.timeout(timeout, onTimeout: () => null);
      await sub.cancel();
      return found;
    } catch (_) {
      return null;
    } finally {
      sock?.close();
    }
  }

  void close() => _client.close();
}
