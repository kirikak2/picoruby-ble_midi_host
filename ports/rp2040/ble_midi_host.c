/*
 * PicoRuby BLE-MIDI Host - RP2040 / RP2350 port (CYW43439 + BTstack:
 * Pico W / Pico 2 W)
 *
 * The API of the ESP32 (NimBLE) port, as a client of picoruby-ble's shared
 * BTstack host (ports/rp2040/btstack_owner.h), next to
 * picoruby-ble_midi_device and the BLE class.
 *
 *   BTstack (polled, thread context): scan reports, GAP events, the GATT
 *                      client's results and notifications -> decoder ->
 *                      the slot's RX ring (midi_timed_ring.h)
 *   any context      : BLE_MIDI_HOST_dev_send_packet -> the slot's TX
 *                      ring, asks the owner for a work call
 *   work call        : TX rings -> encoder -> writes without response
 *
 * Connecting: GAP connect -> MTU (BTstack's GATT client negotiates it on
 * the first query) -> MIDI service -> MIDI I/O characteristic -> CCCD
 * write (Just Works pairing first when the peripheral asks for it).
 *
 * Differences from the ESP32 port:
 *   - CYW43 must be up first (CYW43.init in Ruby).
 *   - Scanning and connection setup are claimed from the owner: the BLE
 *     class's (of higher priority) go first, ours wait and come back after.
 *   - Remembered peripherals are kept in RAM (until reset), and are not
 *     reconnected automatically (auto_connect is only stored).
 *   - BTstack's btstack_config.h (picoruby-ble) sets how many links there
 *     can be; BLE_MIDI_HOST_MAX_DEVICES should stay within it (one link is
 *     for picoruby-ble_midi_device, one for the BLE class).
 *
 * Built with BLE_MIDI_HOST_ENABLED=1 (picoruby-r2p2's CMakeLists.txt sets it
 * where there is a CYW43); stubs otherwise.
 */

#include "../../include/ble_midi_host_config.h"
#include "../../include/ble_midi_host.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>

void BLE_MIDI_HOST_format_addr(const uint8_t a[6], char out[18])
{
    snprintf(out, 18, "%02X:%02X:%02X:%02X:%02X:%02X", a[0], a[1], a[2], a[3], a[4], a[5]);
}

int BLE_MIDI_HOST_parse_addr(const char *s, uint8_t a[6])
{
    if (s == NULL) return -1;
    for (int i = 0; i < 6; i++) {
        int hi, lo;
        if (!isxdigit((unsigned char)s[0]) || !isxdigit((unsigned char)s[1])) return -1;
        hi = isdigit((unsigned char)s[0]) ? s[0] - '0' : (toupper((unsigned char)s[0]) - 'A' + 10);
        lo = isdigit((unsigned char)s[1]) ? s[1] - '0' : (toupper((unsigned char)s[1]) - 'A' + 10);
        a[i] = (uint8_t)(hi << 4 | lo);
        s += 2;
        if (i < 5) {
            if (*s != ':' && *s != '-') return -1;
            s++;
        }
    }
    return *s == '\0' ? 0 : -1;
}

#if BLE_MIDI_HOST_ENABLED

#include <stdlib.h>

#include "btstack.h"
#include "hardware/sync.h"
#include "pico/time.h"

#include "btstack_owner.h"      /* picoruby-ble ports/rp2040 */
#include "ble_midi_codec.h"     /* picoruby-midi_transport */
#include "midi_timed_ring.h"    /* picoruby-midi_transport */
#include "midi_transport.h"     /* picoruby-midi_transport */

#define TX_MASK (BLE_MIDI_HOST_TX_PACKETS - 1)
/* A write carries MTU - 3; HCI_ACL_PAYLOAD_SIZE caps the MTU */
#define TX_BUF_MAX 256

typedef struct {
    uint8_t  p[4];
    uint16_t ts;
} tx_entry_t;

typedef enum {
    STEP_NONE = 0,
    STEP_SERVICE,
    STEP_CHARACTERISTIC,
    STEP_CCCD,
} step_t;

typedef struct {
    volatile ble_midi_host_slot_status_t status;
    volatile hci_con_handle_t conn;
    bd_addr_t  addr;                  /* most significant first */
    uint8_t    addr_type;
    bool       used;                  /* has (had) a peripheral */
    char       name[32];
    step_t     step;
    bool       found;
    gatt_client_service_t service;
    gatt_client_characteristic_t chr;
    gatt_client_notification_t listener;
    bool       listening;
    bool       security_tried;
    volatile uint16_t mtu;

    midi_transport_t transport;
    midi_tmask_t bit;

    midi_timed_ring_t *rx;
    ble_midi_decoder_t dec;
    ble_midi_sync_t sync;
    int64_t rx_now;
    int32_t rx_budget;

    tx_entry_t *tx;
    volatile uint32_t tx_head, tx_tail;
    uint8_t *txbuf;
    size_t   tx_pending;
    uint8_t  tx_done;
    ble_midi_encoder_t enc;
    bool     enc_open;

    ble_midi_host_stats_t stats;
} slot_t;

typedef struct {
    uint8_t type;
    bd_addr_t addr;
    char    name[25];
} known_t;

static bool s_inited;
static slot_t *s_slots;               /* BLE_MIDI_HOST_MAX_DEVICES */

static volatile bool s_wanted;
static volatile bool s_held;
static volatile bool s_auto = true;   /* stored only (see the top) */

static volatile bool s_scanning;      /* asked for, running or about to */
static bool s_scan_running;           /* gap_start_scan done */
static uint32_t s_scan_ms;
static btstack_timer_source_t s_scan_timer;
static ble_midi_peer_t *s_results;    /* BLE_MIDI_HOST_MAX_RESULTS */
static int s_result_count;

static int s_connect_slot = -1;       /* asked for, waiting for the host / the scan */
static int s_connecting = -1;         /* slot of the gap_connect in progress */

static known_t s_known[BLE_MIDI_HOST_MAX_KNOWN];
static int s_known_count;

static volatile int32_t s_rx_latency = BLE_MIDI_HOST_RX_LATENCY_US;

/* The UUIDs as BTstack's GATT client takes them (big-endian) */
static uint8_t s_svc_uuid[16];
static uint8_t s_chr_uuid[16];

static picoruby_btstack_client_t s_client;
static void gatt_event(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size);

static inline int64_t now_us(void)
{
    return (int64_t)time_us_64();
}

static inline uint16_t now_ts(void)
{
    return (uint16_t)((now_us() / 1000) & BLE_MIDI_TS_MASK);
}

static slot_t *slot_at(int i)
{
    if (s_slots == NULL || i < 0 || i >= BLE_MIDI_HOST_MAX_DEVICES) return NULL;
    return &s_slots[i];
}

static slot_t *slot_by_conn(hci_con_handle_t conn)
{
    if (s_slots == NULL || conn == HCI_CON_HANDLE_INVALID) return NULL;
    for (int i = 0; i < BLE_MIDI_HOST_MAX_DEVICES; i++) {
        if (s_slots[i].status != BLE_MIDI_HOST_SLOT_FREE && s_slots[i].conn == conn) return &s_slots[i];
    }
    return NULL;
}

static int slot_index(const slot_t *s) { return (int)(s - s_slots); }

/* ---------------------------------------------------------------------
 * Remembered peripherals (RAM)
 * ------------------------------------------------------------------- */

static int known_find(const bd_addr_t a)
{
    for (int i = 0; i < s_known_count; i++) {
        if (memcmp(s_known[i].addr, a, 6) == 0) return i;
    }
    return -1;
}

static void known_remember(const slot_t *s)
{
    int i = known_find(s->addr);
    if (i < 0) {
        if (s_known_count == BLE_MIDI_HOST_MAX_KNOWN) {   /* drop the oldest */
            memmove(&s_known[0], &s_known[1], sizeof(known_t) * (BLE_MIDI_HOST_MAX_KNOWN - 1));
            s_known_count--;
        }
        i = s_known_count++;
    }
    s_known[i].type = s->addr_type;
    memcpy(s_known[i].addr, s->addr, 6);
    strncpy(s_known[i].name, s->name, sizeof(s_known[i].name) - 1);
    s_known[i].name[sizeof(s_known[i].name) - 1] = '\0';
}

/* ---------------------------------------------------------------------
 * RX / TX
 * ------------------------------------------------------------------- */

static int32_t rx_budget(const slot_t *s)
{
    int32_t l = s_rx_latency;
    if (l < 0) return ble_midi_sync_auto_budget(s->stats.interval_1250us);
    return l;
}

static void rx_push(void *arg, const uint8_t pkt[4], uint16_t ts)
{
    slot_t *s = (slot_t *)arg;
    int64_t at = ble_midi_sync_release(&s->sync, ts, s->rx_now, s->rx_budget);
    if (!midi_timed_ring_push(s->rx, pkt, at, ble_midi_sync_sent_us(&s->sync))) {
        s->stats.rx_dropped++;
        return;
    }
    s->stats.rx_messages++;
}

static void tx_clear(slot_t *s)
{
    uint32_t irq = save_and_disable_interrupts();
    s->tx_tail = s->tx_head;
    restore_interrupts(irq);
    s->tx_pending = 0;
    s->tx_done = 0;
    s->enc_open = false;
    s->enc.sysex_open = false;
}

/* true: written (or the link is gone); false: again on
 * GATT_EVENT_CAN_WRITE_WITHOUT_RESPONSE */
static bool write_out(slot_t *s, const uint8_t *buf, size_t len)
{
    if (s->status != BLE_MIDI_HOST_SLOT_CONNECTED) return true;
    uint8_t rc = gatt_client_write_value_of_characteristic_without_response(
        s->conn, s->chr.value_handle, (uint16_t)len, (uint8_t *)buf);
    if (rc == ERROR_CODE_SUCCESS) {
        s->stats.tx_packets++;
        return true;
    }
    if (rc == GATT_CLIENT_BUSY || rc == BTSTACK_ACL_BUFFERS_FULL) {
        s->stats.tx_retries++;
        gatt_client_request_can_write_without_response_event(gatt_event, s->conn);
        return false;
    }
    return true;
}

static void tx_flush(slot_t *s)
{
    if (s->status != BLE_MIDI_HOST_SLOT_CONNECTED) {
        tx_clear(s);
        return;
    }
    if (s->tx_pending) {
        if (!write_out(s, s->txbuf, s->tx_pending)) return;
        s->tx_pending = 0;
        s->enc_open = false;
    }
    size_t cap = (size_t)s->mtu - 3;
    if (cap > TX_BUF_MAX) cap = TX_BUF_MAX;
    if (cap < 5) cap = 5;

    for (;;) {
        tx_entry_t ent;
        uint32_t irq = save_and_disable_interrupts();
        bool empty = (s->tx_tail == s->tx_head);
        if (!empty) ent = s->tx[s->tx_tail];
        restore_interrupts(irq);
        if (empty) break;

        if (!s->enc_open) {
            ble_midi_encoder_begin(&s->enc, s->txbuf, cap, ent.ts);
            s->enc_open = true;
        }
        uint8_t done = s->tx_done;
        if (ble_midi_encode(&s->enc, ent.p, ent.ts, &done)) {
            s->tx_done = 0;
            irq = save_and_disable_interrupts();
            s->tx_tail = (s->tx_tail + 1) & TX_MASK;
            restore_interrupts(irq);
            continue;
        }
        s->tx_done = done;
        if (!write_out(s, s->txbuf, s->enc.len)) {
            s->tx_pending = s->enc.len;
            return;
        }
        s->enc_open = false;
    }
    if (s->enc_open && ble_midi_encoder_pending(&s->enc)) {
        if (!write_out(s, s->txbuf, s->enc.len)) {
            s->tx_pending = s->enc.len;
            return;
        }
    }
    s->enc_open = false;
}

/* ---------------------------------------------------------------------
 * Links
 * ------------------------------------------------------------------- */

static void slot_link_down(slot_t *s)
{
    bool was = s->status == BLE_MIDI_HOST_SLOT_CONNECTED;
    if (s->listening) {
        gatt_client_stop_listening_for_characteristic_value_updates(&s->listener);
        s->listening = false;
    }
    s->status = BLE_MIDI_HOST_SLOT_FREE;
    s->conn = HCI_CON_HANDLE_INVALID;
    s->step = STEP_NONE;
    s->mtu = 23;
    tx_clear(s);
    ble_midi_decoder_reset(&s->dec);
    ble_midi_sync_reset(&s->sync);
    if (s->rx) midi_timed_ring_clear(s->rx);
    if (was) MIDI_transport_notify(s->bit, MIDI_TRANSPORT_EV_DISCONNECTED);
}

static void fail(slot_t *s, int status, const char *step)
{
    printf("BLE-MIDI host: slot %d: %s failed (0x%02X)\n", slot_index(s), step, status);
    s->stats.last_error = status;
    if (s->conn != HCI_CON_HANDLE_INVALID) gap_disconnect(s->conn);
}

static void subscribe(slot_t *s)
{
    s->status = BLE_MIDI_HOST_SLOT_SUBSCRIBING;
    s->step = STEP_CCCD;
    if (!s->listening) {
        gatt_client_listen_for_characteristic_value_updates(&s->listener, gatt_event, s->conn, &s->chr);
        s->listening = true;
    }
    uint8_t rc = gatt_client_write_client_characteristic_configuration(
        gatt_event, s->conn, &s->chr, GATT_CLIENT_CHARACTERISTICS_CONFIGURATION_NOTIFICATION);
    if (rc != ERROR_CODE_SUCCESS) fail(s, rc, "subscribing");
}

static void query_done(slot_t *s, uint8_t att_status)
{
    switch (s->step) {
    case STEP_SERVICE:
        if (att_status != ATT_ERROR_SUCCESS) { fail(s, att_status, "service discovery"); break; }
        if (!s->found) { fail(s, ATT_ERROR_ATTRIBUTE_NOT_FOUND, "finding the MIDI service"); break; }
        s->found = false;
        s->step = STEP_CHARACTERISTIC;
        if (gatt_client_discover_characteristics_for_service_by_uuid128(
                gatt_event, s->conn, &s->service, s_chr_uuid) != ERROR_CODE_SUCCESS) {
            fail(s, 0, "characteristic discovery");
        }
        break;

    case STEP_CHARACTERISTIC:
        if (att_status != ATT_ERROR_SUCCESS) { fail(s, att_status, "characteristic discovery"); break; }
        if (!s->found) { fail(s, ATT_ERROR_ATTRIBUTE_NOT_FOUND, "finding the MIDI characteristic"); break; }
        subscribe(s);
        break;

    case STEP_CCCD:
        if (att_status == ATT_ERROR_SUCCESS) {
            s->step = STEP_NONE;
            s->status = BLE_MIDI_HOST_SLOT_CONNECTED;
            uint16_t mtu;
            if (gatt_client_get_mtu(s->conn, &mtu) == ERROR_CODE_SUCCESS) s->mtu = mtu;
            known_remember(s);
            printf("BLE-MIDI host: slot %d: \"%s\" connected (MTU %u)\n",
                   slot_index(s), s->name, (unsigned)s->mtu);
            MIDI_transport_notify(s->bit, MIDI_TRANSPORT_EV_CONNECTED);
            break;
        }
        if (!s->security_tried
            && (att_status == ATT_ERROR_INSUFFICIENT_AUTHENTICATION
                || att_status == ATT_ERROR_INSUFFICIENT_ENCRYPTION)) {
            /* pair (Just Works), then subscribe again (SM_EVENT_PAIRING_COMPLETE) */
            s->security_tried = true;
            sm_request_pairing(s->conn);
            break;
        }
        fail(s, att_status, "subscribing");
        break;

    default:
        break;
    }
}

static void gatt_event(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size)
{
    (void)channel; (void)size;
    if (packet_type != HCI_EVENT_PACKET) return;
    switch (hci_event_packet_get_type(packet)) {
    case GATT_EVENT_SERVICE_QUERY_RESULT: {
        slot_t *s = slot_by_conn(gatt_event_service_query_result_get_handle(packet));
        if (s && s->step == STEP_SERVICE && !s->found) {
            gatt_event_service_query_result_get_service(packet, &s->service);
            s->found = true;
        }
        break;
    }
    case GATT_EVENT_CHARACTERISTIC_QUERY_RESULT: {
        slot_t *s = slot_by_conn(gatt_event_characteristic_query_result_get_handle(packet));
        if (s && s->step == STEP_CHARACTERISTIC && !s->found) {
            gatt_event_characteristic_query_result_get_characteristic(packet, &s->chr);
            s->found = true;
        }
        break;
    }
    case GATT_EVENT_QUERY_COMPLETE: {
        slot_t *s = slot_by_conn(gatt_event_query_complete_get_handle(packet));
        if (s) query_done(s, gatt_event_query_complete_get_att_status(packet));
        break;
    }
    case GATT_EVENT_NOTIFICATION: {
        slot_t *s = slot_by_conn(gatt_event_notification_get_handle(packet));
        if (s == NULL || gatt_event_notification_get_value_handle(packet) != s->chr.value_handle) break;
        s->stats.rx_packets++;
        s->rx_now = now_us();
        s->rx_budget = rx_budget(s);
        ble_midi_decode(&s->dec, gatt_event_notification_get_value(packet),
                        gatt_event_notification_get_value_length(packet), rx_push, s);
        midi_timed_ring_commit(s->rx);
        s->stats.decode_errors = s->dec.errors;
        break;
    }
    case GATT_EVENT_MTU: {
        slot_t *s = slot_by_conn(gatt_event_mtu_get_handle(packet));
        if (s) s->mtu = gatt_event_mtu_get_MTU(packet);
        break;
    }
    case GATT_EVENT_CAN_WRITE_WITHOUT_RESPONSE: {
        slot_t *s = slot_by_conn(gatt_event_can_write_without_response_get_handle(packet));
        if (s) tx_flush(s);
        break;
    }
    default:
        break;
    }
}

/* ---------------------------------------------------------------------
 * Scanning
 * ------------------------------------------------------------------- */

/* Scanning and connection setup are claimed from the shared host: let go
 * when neither is going on */
static void central_done(void)
{
    if (!s_scanning && s_connecting < 0 && s_connect_slot < 0) {
        picoruby_btstack_unclaim(&s_client, PICORUBY_BTSTACK_PROC_CENTRAL);
    }
}

static void scan_stop_now(void)
{
    btstack_run_loop_remove_timer(&s_scan_timer);
    if (s_scan_running) picoruby_btstack_scan(&s_client, false);
    s_scan_running = false;
    s_scanning = false;
    central_done();
}

static void do_connect(void);

static void scan_timeout(btstack_timer_source_t *ts)
{
    (void)ts;
    scan_stop_now();
    do_connect();   /* a connect may wait for the scan to end */
}

static void scan_begin(void)
{
    if (!s_scanning || s_scan_running || !s_held || !picoruby_btstack_ready()) return;
    if (s_connecting >= 0) return;
    /* the BLE class may be scanning (it has priority): then ours waits for
     * proc_free */
    if (!picoruby_btstack_claim(&s_client, PICORUBY_BTSTACK_PROC_CENTRAL)) return;
    /* active (scan responses carry the names), 30 ms every 30 ms */
    gap_set_scan_parameters(1, 0x30, 0x30);
    picoruby_btstack_scan(&s_client, true);
    s_scan_running = true;
    btstack_run_loop_remove_timer(&s_scan_timer);   /* still in after a yield */
    btstack_run_loop_set_timer_handler(&s_scan_timer, scan_timeout);
    btstack_run_loop_set_timer(&s_scan_timer, s_scan_ms);
    btstack_run_loop_add_timer(&s_scan_timer);
}

static void results_add(const uint8_t *packet)
{
    bd_addr_t addr;
    gap_event_advertising_report_get_address(packet, addr);
    const uint8_t *data = gap_event_advertising_report_get_data(packet);
    uint8_t len = gap_event_advertising_report_get_data_length(packet);

    bool midi = false;
    const uint8_t *name = NULL;
    uint8_t name_len = 0;
    ad_context_t ctx;
    for (ad_iterator_init(&ctx, len, data); ad_iterator_has_more(&ctx); ad_iterator_next(&ctx)) {
        uint8_t type = ad_iterator_get_data_type(&ctx);
        uint8_t n = ad_iterator_get_data_len(&ctx);
        const uint8_t *d = ad_iterator_get_data(&ctx);
        switch (type) {
        case BLUETOOTH_DATA_TYPE_COMPLETE_LIST_OF_128_BIT_SERVICE_CLASS_UUIDS:
        case BLUETOOTH_DATA_TYPE_INCOMPLETE_LIST_OF_128_BIT_SERVICE_CLASS_UUIDS:
            for (uint8_t i = 0; i + 16 <= n; i += 16) {
                if (memcmp(d + i, BLE_MIDI_SERVICE_UUID_LE, 16) == 0) midi = true;
            }
            break;
        case BLUETOOTH_DATA_TYPE_COMPLETE_LOCAL_NAME:
        case BLUETOOTH_DATA_TYPE_SHORTENED_LOCAL_NAME:
            name = d;
            name_len = n;
            break;
        default:
            break;
        }
    }

    int idx = -1;
    for (int i = 0; i < s_result_count; i++) {
        if (memcmp(s_results[i].addr, addr, 6) == 0) { idx = i; break; }
    }
    if (idx < 0 && midi && s_result_count < BLE_MIDI_HOST_MAX_RESULTS) {
        idx = s_result_count++;
        memset(&s_results[idx], 0, sizeof(s_results[idx]));
        memcpy(s_results[idx].addr, addr, 6);
        s_results[idx].addr_type = gap_event_advertising_report_get_address_type(packet);
    }
    if (idx >= 0) {
        s_results[idx].rssi = gap_event_advertising_report_get_rssi(packet);
        if (name && name_len > 0) {
            size_t n = name_len < sizeof(s_results[idx].name) - 1 ? name_len : sizeof(s_results[idx].name) - 1;
            memcpy(s_results[idx].name, name, n);
            s_results[idx].name[n] = '\0';
        }
    }
}

/* ---------------------------------------------------------------------
 * Connecting
 * ------------------------------------------------------------------- */

static void do_connect(void)
{
    if (s_connect_slot < 0 || s_connecting >= 0) return;
    if (!s_held || !picoruby_btstack_ready()) return;
    if (!picoruby_btstack_claim(&s_client, PICORUBY_BTSTACK_PROC_CENTRAL)) return;   /* proc_free */
    if (s_scan_running) {   /* connect when the scan is off */
        btstack_run_loop_remove_timer(&s_scan_timer);
        picoruby_btstack_scan(&s_client, false);
        s_scan_running = false;
        s_scanning = false;
    }
    slot_t *s = &s_slots[s_connect_slot];
    gap_set_connection_parameters(0x0060, 0x0030,
                                  BLE_MIDI_HOST_CONN_ITVL_MIN, BLE_MIDI_HOST_CONN_ITVL_MAX,
                                  0, 200,      /* latency, supervision timeout 2 s */
                                  0x0000, 0x0000);
    uint8_t rc = picoruby_btstack_connect(&s_client, s->addr, (bd_addr_type_t)s->addr_type);
    if (rc != ERROR_CODE_SUCCESS) {
        printf("BLE-MIDI host: slot %d: connect failed (0x%02X)\n", s_connect_slot, rc);
        s->stats.last_error = rc;
        s_connect_slot = -1;
        slot_link_down(s);
        central_done();
        return;
    }
    s_connecting = s_connect_slot;
    s_connect_slot = -1;
}

static void on_connection_complete(const uint8_t *packet)
{
    if (s_connecting < 0) return;
    slot_t *s = &s_slots[s_connecting];
    s_connecting = -1;
    central_done();     /* the connection setup ended */
    uint8_t status = gap_subevent_le_connection_complete_get_status(packet);
    if (status != ERROR_CODE_SUCCESS) {
        printf("BLE-MIDI host: slot %d: connect failed (0x%02X)\n", slot_index(s), status);
        s->stats.last_error = status;
        slot_link_down(s);
        return;
    }
    s->conn = gap_subevent_le_connection_complete_get_connection_handle(packet);
    s->stats.connections++;
    s->stats.interval_1250us = gap_subevent_le_connection_complete_get_conn_interval(packet);
    s->stats.encrypted = false;
    s->stats.bonded = false;
    s->security_tried = false;
    s->found = false;
    s->status = BLE_MIDI_HOST_SLOT_DISCOVERING;
    if (!s_wanted) {
        gap_disconnect(s->conn);
        return;
    }
    s->step = STEP_SERVICE;
    if (gatt_client_discover_primary_services_by_uuid128(gatt_event, s->conn, s_svc_uuid)
        != ERROR_CODE_SUCCESS) {
        fail(s, 0, "service discovery");
    }
}

/* ---------------------------------------------------------------------
 * The BTstack client
 * ------------------------------------------------------------------- */

static void on_event(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size)
{
    (void)channel; (void)size;
    if (packet_type != HCI_EVENT_PACKET || !s_held) return;

    switch (hci_event_packet_get_type(packet)) {
    case GAP_EVENT_ADVERTISING_REPORT:
        if (s_scan_running) results_add(packet);
        break;

    case HCI_EVENT_META_GAP:
        if (hci_event_gap_meta_get_subevent_code(packet) == GAP_SUBEVENT_LE_CONNECTION_COMPLETE
            && gap_subevent_le_connection_complete_get_role(packet) == HCI_ROLE_MASTER) {
            on_connection_complete(packet);
        }
        break;

    case HCI_EVENT_LE_META:
        if (hci_event_le_meta_get_subevent_code(packet) == HCI_SUBEVENT_LE_CONNECTION_UPDATE_COMPLETE) {
            slot_t *s = slot_by_conn(hci_subevent_le_connection_update_complete_get_connection_handle(packet));
            if (s) s->stats.interval_1250us = hci_subevent_le_connection_update_complete_get_conn_interval(packet);
        }
        break;

    case HCI_EVENT_DISCONNECTION_COMPLETE: {
        slot_t *s = slot_by_conn(hci_event_disconnection_complete_get_connection_handle(packet));
        if (s) {
            printf("BLE-MIDI host: slot %d: \"%s\" disconnected (reason 0x%02X)\n",
                   slot_index(s), s->name, hci_event_disconnection_complete_get_reason(packet));
            slot_link_down(s);
        }
        break;
    }

    case HCI_EVENT_ENCRYPTION_CHANGE: {
        slot_t *s = slot_by_conn(hci_event_encryption_change_get_connection_handle(packet));
        if (s) s->stats.encrypted = hci_event_encryption_change_get_encryption_enabled(packet) != 0;
        break;
    }

    case SM_EVENT_PAIRING_COMPLETE: {
        slot_t *s = slot_by_conn(sm_event_pairing_complete_get_handle(packet));
        if (s == NULL) break;
        if (sm_event_pairing_complete_get_status(packet) == ERROR_CODE_SUCCESS) {
            s->stats.bonded = true;
            if (s->status == BLE_MIDI_HOST_SLOT_SUBSCRIBING) subscribe(s);
        } else if (s->status == BLE_MIDI_HOST_SLOT_SUBSCRIBING) {
            fail(s, sm_event_pairing_complete_get_status(packet), "pairing");
        }
        break;
    }

    default:
        break;
    }
}

static void client_ready(void)
{
    scan_begin();
    do_connect();
}

static void client_down(int reason)
{
    (void)reason;
    s_scan_running = false;
    s_scanning = false;
    btstack_run_loop_remove_timer(&s_scan_timer);
    if (s_connecting >= 0) {
        slot_link_down(&s_slots[s_connecting]);
        s_connecting = -1;
    }
    for (int i = 0; i < BLE_MIDI_HOST_MAX_DEVICES; i++) {
        if (s_slots[i].status != BLE_MIDI_HOST_SLOT_FREE
            && s_slots[i].status != BLE_MIDI_HOST_SLOT_CONNECTING) {
            slot_link_down(&s_slots[i]);
        }
    }
}

static void client_work(void)
{
    for (int i = 0; i < BLE_MIDI_HOST_MAX_DEVICES; i++) tx_flush(&s_slots[i]);
}

/* The BLE class took the scan / connection setup: the owner has stopped
 * it. The scan goes on (until its timer) and the connection is set up
 * again after proc_free. */
static void client_yield(int proc)
{
    if (proc != PICORUBY_BTSTACK_PROC_CENTRAL) return;
    s_scan_running = false;
    if (s_connecting >= 0) {
        s_connect_slot = s_connecting;
        s_connecting = -1;
    }
}

static void client_proc_free(int proc)
{
    if (proc != PICORUBY_BTSTACK_PROC_CENTRAL) return;
    do_connect();
    scan_begin();
}

static picoruby_btstack_client_t s_client = {
    .name = "BLE-MIDI host",
    .priority = 0,
    .on_ready = client_ready,
    .on_reset = client_down,
    .on_event = on_event,
    .on_work = client_work,
    .yield = client_yield,
    .proc_free = client_proc_free,
};

static void do_disable(void)
{
    scan_stop_now();
    if (s_connecting >= 0) {
        picoruby_btstack_connect_cancel(&s_client);
        slot_link_down(&s_slots[s_connecting]);
        s_connecting = -1;
    }
    if (s_connect_slot >= 0) {
        slot_link_down(&s_slots[s_connect_slot]);
        s_connect_slot = -1;
    }
    for (int i = 0; i < BLE_MIDI_HOST_MAX_DEVICES; i++) {
        slot_t *s = &s_slots[i];
        if (s->conn != HCI_CON_HANDLE_INVALID) gap_disconnect(s->conn);
        if (s->status != BLE_MIDI_HOST_SLOT_FREE) slot_link_down(s);
    }
    s_held = false;
    picoruby_btstack_release(&s_client);
}

/* ---------------------------------------------------------------------
 * Transport + public API
 * ------------------------------------------------------------------- */

static int t_send(void *ctx, uint8_t cable, uint8_t cin, uint8_t b1, uint8_t b2, uint8_t b3)
{
    return BLE_MIDI_HOST_dev_send_packet((int)(intptr_t)ctx, cable, cin, b1, b2, b3);
}
static int t_read(void *ctx, uint8_t *buf, size_t maxlen)
{
    return BLE_MIDI_HOST_dev_read_packet((int)(intptr_t)ctx, buf, maxlen);
}
static int t_avail(void *ctx) { return BLE_MIDI_HOST_dev_bytes_available((int)(intptr_t)ctx); }
static bool t_connected(void *ctx) { return BLE_MIDI_HOST_dev_connected((int)(intptr_t)ctx); }

static const midi_transport_ops_t s_ops = {
    .send_packet     = t_send,
    .read_bytes      = t_read,
    .bytes_available = t_avail,
    .is_connected    = t_connected,
    .transport_id    = MIDI_TRANSPORT_ID_BLE,
};

static void rx_wake(void *arg)
{
    MIDI_transport_notify(((slot_t *)arg)->bit, MIDI_TRANSPORT_EV_DATA_READY);
}

static void register_slot(int i)
{
    slot_t *s = &s_slots[i];
    if (s->bit != 0) return;
    s->transport.ops = &s_ops;
    s->transport.ctx = (void *)(intptr_t)i;
    s->bit = MIDI_transport_register_with(&s->transport,
                                          MIDI_TRANSPORT_F_PACKET_SOURCE | MIDI_TRANSPORT_F_TRACK_CLOCK);
}

int BLE_MIDI_HOST_init(void)
{
    if (s_inited) return 0;
    s_slots = calloc(BLE_MIDI_HOST_MAX_DEVICES, sizeof(slot_t));
    s_results = calloc(BLE_MIDI_HOST_MAX_RESULTS, sizeof(ble_midi_peer_t));
    if (!s_slots || !s_results) goto fail;
    for (int i = 0; i < BLE_MIDI_HOST_MAX_DEVICES; i++) {
        slot_t *s = &s_slots[i];
        s->rx = midi_timed_ring_new(BLE_MIDI_HOST_RX_PACKETS, "ble_midi_host_rx", rx_wake, s);
        s->tx = calloc(BLE_MIDI_HOST_TX_PACKETS, sizeof(tx_entry_t));
        s->txbuf = malloc(TX_BUF_MAX);
        if (!s->rx || !s->tx || !s->txbuf) goto fail;
        s->conn = HCI_CON_HANDLE_INVALID;
        s->mtu = 23;
        ble_midi_decoder_reset(&s->dec);
    }
    reverse_128(BLE_MIDI_SERVICE_UUID_LE, s_svc_uuid);
    reverse_128(BLE_MIDI_CHAR_UUID_LE, s_chr_uuid);
    s_inited = true;
    return 0;

fail:
    printf("BLE-MIDI host: out of memory\n");
    if (s_slots) {
        for (int i = 0; i < BLE_MIDI_HOST_MAX_DEVICES; i++) {
            midi_timed_ring_free(s_slots[i].rx);
            free(s_slots[i].tx);
            free(s_slots[i].txbuf);
        }
    }
    free(s_slots); s_slots = NULL;
    free(s_results); s_results = NULL;
    return -1;
}

bool BLE_MIDI_HOST_available(void) { return true; }

/* Called from the VM: BTstack runs in the same (polled) thread context */
int BLE_MIDI_HOST_enable(bool on)
{
    if (BLE_MIDI_HOST_init() != 0) return -1;
    s_wanted = on;
    if (on) {
        if (!s_held) {
            if (picoruby_btstack_acquire(&s_client) != 0) {
                s_wanted = false;
                return -1;
            }
            s_held = true;
        }
    } else if (s_held) {
        do_disable();
    }
    return 0;
}

bool BLE_MIDI_HOST_is_enabled(void) { return s_wanted; }
bool BLE_MIDI_HOST_is_ready(void) { return s_held && picoruby_btstack_ready(); }

void BLE_MIDI_HOST_set_auto_connect(bool on) { s_auto = on; }
bool BLE_MIDI_HOST_auto_connect(void) { return s_auto; }

int BLE_MIDI_HOST_scan_start(uint32_t duration_ms)
{
    if (BLE_MIDI_HOST_init() != 0) return -1;
    if (!s_wanted && BLE_MIDI_HOST_enable(true) != 0) return -1;
    if (s_scan_running) scan_stop_now();
    s_result_count = 0;
    s_scan_ms = duration_ms ? duration_ms : 5000;
    s_scanning = true;
    scan_begin();   /* or when the host is up */
    return 0;
}

void BLE_MIDI_HOST_scan_stop(void) { scan_stop_now(); }
bool BLE_MIDI_HOST_scanning(void) { return s_scanning; }

int BLE_MIDI_HOST_scan_results(ble_midi_peer_t *out, int max)
{
    if (s_results == NULL || out == NULL) return 0;
    int n = s_result_count < max ? s_result_count : max;
    memcpy(out, s_results, sizeof(ble_midi_peer_t) * (size_t)n);
    for (int i = 0; i < n; i++) {
        out[i].known = known_find(out[i].addr) >= 0;
        for (int j = 0; j < BLE_MIDI_HOST_MAX_DEVICES; j++) {
            if (s_slots[j].status != BLE_MIDI_HOST_SLOT_FREE
                && memcmp(s_slots[j].addr, out[i].addr, 6) == 0) out[i].connected = true;
        }
    }
    return n;
}

/* Name for a peripheral from the scan results or the remembered list */
static void lookup_name(const bd_addr_t a, char *out, size_t cap)
{
    out[0] = '\0';
    for (int i = 0; i < s_result_count; i++) {
        if (memcmp(s_results[i].addr, a, 6) == 0 && s_results[i].name[0]) {
            strncpy(out, s_results[i].name, cap - 1);
            out[cap - 1] = '\0';
        }
    }
    if (out[0]) return;
    int k = known_find(a);
    if (k >= 0) {
        strncpy(out, s_known[k].name, cap - 1);
        out[cap - 1] = '\0';
    }
    if (out[0] == '\0') snprintf(out, cap, "BLE %02X%02X", a[4], a[5]);
}

int BLE_MIDI_HOST_connect(const uint8_t addr[6], uint8_t addr_type)
{
    if (BLE_MIDI_HOST_init() != 0 || addr == NULL) return -1;
    if (!s_wanted && BLE_MIDI_HOST_enable(true) != 0) return -1;
    if (s_connect_slot >= 0 || s_connecting >= 0) return -1;   /* one at a time */

    int pick = -1;
    for (int i = 0; i < BLE_MIDI_HOST_MAX_DEVICES; i++) {
        if (s_slots[i].used && memcmp(s_slots[i].addr, addr, 6) == 0) {
            if (s_slots[i].status != BLE_MIDI_HOST_SLOT_FREE) return i;   /* already */
            pick = i;
            break;
        }
    }
    for (int i = 0; pick < 0 && i < BLE_MIDI_HOST_MAX_DEVICES; i++) {
        if (!s_slots[i].used) pick = i;
    }
    for (int i = 0; pick < 0 && i < BLE_MIDI_HOST_MAX_DEVICES; i++) {
        if (s_slots[i].status == BLE_MIDI_HOST_SLOT_FREE) pick = i;
    }
    if (pick < 0) return -1;

    slot_t *s = &s_slots[pick];
    s->used = true;
    s->addr_type = addr_type;
    memcpy(s->addr, addr, 6);
    lookup_name(s->addr, s->name, sizeof(s->name));
    memset(&s->stats, 0, sizeof(s->stats));
    s->status = BLE_MIDI_HOST_SLOT_CONNECTING;
    register_slot(pick);
    s_connect_slot = pick;
    do_connect();   /* or when the host is up */
    return pick;
}

void BLE_MIDI_HOST_disconnect(int slot)
{
    slot_t *s = slot_at(slot);
    if (s == NULL || s->status == BLE_MIDI_HOST_SLOT_FREE) return;
    if (s->status == BLE_MIDI_HOST_SLOT_CONNECTING) {
        if (s_connecting == slot) {
            picoruby_btstack_connect_cancel(&s_client);
            s_connecting = -1;
        }
        if (s_connect_slot == slot) s_connect_slot = -1;
        slot_link_down(s);
        central_done();
        return;
    }
    /* HCI_EVENT_DISCONNECTION_COMPLETE frees the slot */
    if (s->conn != HCI_CON_HANDLE_INVALID) gap_disconnect(s->conn);
}

int BLE_MIDI_HOST_known(ble_midi_peer_t *out, int max)
{
    if (out == NULL) return 0;
    int n = s_known_count < max ? s_known_count : max;
    for (int i = 0; i < n; i++) {
        memset(&out[i], 0, sizeof(out[i]));
        memcpy(out[i].addr, s_known[i].addr, 6);
        out[i].addr_type = s_known[i].type;
        strncpy(out[i].name, s_known[i].name, sizeof(out[i].name) - 1);
        out[i].known = true;
        for (int j = 0; s_slots && j < BLE_MIDI_HOST_MAX_DEVICES; j++) {
            if (s_slots[j].status != BLE_MIDI_HOST_SLOT_FREE
                && memcmp(s_slots[j].addr, out[i].addr, 6) == 0) out[i].connected = true;
        }
    }
    return n;
}

int BLE_MIDI_HOST_forget(const uint8_t addr[6])
{
    if (addr == NULL) return -1;
    for (int i = 0; s_slots && i < BLE_MIDI_HOST_MAX_DEVICES; i++) {
        if (s_slots[i].status != BLE_MIDI_HOST_SLOT_FREE && memcmp(s_slots[i].addr, addr, 6) == 0) {
            BLE_MIDI_HOST_disconnect(i);
        }
    }
    int k = known_find(addr);
    if (k < 0) return -1;
    uint8_t type = s_known[k].type;
    memmove(&s_known[k], &s_known[k + 1], sizeof(known_t) * (size_t)(s_known_count - 1 - k));
    s_known_count--;
    if (s_held) {
        bd_addr_t a;
        memcpy(a, addr, 6);
        gap_delete_bonding((bd_addr_type_t)type, a);
    }
    return 0;
}

int BLE_MIDI_HOST_dev_status(int slot)
{
    slot_t *s = slot_at(slot);
    return s ? (int)s->status : BLE_MIDI_HOST_SLOT_FREE;
}

midi_tmask_t BLE_MIDI_HOST_dev_bit(int slot)
{
    slot_t *s = slot_at(slot);
    return s ? s->bit : 0;
}

bool BLE_MIDI_HOST_dev_connected(int slot)
{
    slot_t *s = slot_at(slot);
    return s && s->status == BLE_MIDI_HOST_SLOT_CONNECTED;
}

int BLE_MIDI_HOST_dev_info(int slot, ble_midi_peer_t *out)
{
    slot_t *s = slot_at(slot);
    if (s == NULL || out == NULL || !s->used) return -1;
    memset(out, 0, sizeof(*out));
    memcpy(out->addr, s->addr, 6);
    out->addr_type = s->addr_type;
    strncpy(out->name, s->name, sizeof(out->name) - 1);
    out->connected = s->status == BLE_MIDI_HOST_SLOT_CONNECTED;
    out->known = known_find(s->addr) >= 0;
    return 0;
}

void BLE_MIDI_HOST_dev_stats(int slot, ble_midi_host_stats_t *out)
{
    if (out == NULL) return;
    slot_t *s = slot_at(slot);
    if (s == NULL) {
        memset(out, 0, sizeof(*out));
        return;
    }
    *out = s->stats;
    out->status = s->status;
    out->mtu = s->mtu;
    out->rx_late = s->sync.late;
    out->rx_latency_us = rx_budget(s);
}

int BLE_MIDI_HOST_dev_send_packet(int slot, uint8_t cable, uint8_t cin,
                                  uint8_t b1, uint8_t b2, uint8_t b3)
{
    (void)cable;
    slot_t *s = slot_at(slot);
    if (s == NULL) return -1;
    if (s->status != BLE_MIDI_HOST_SLOT_CONNECTED) {
        s->stats.tx_dropped++;
        return -1;
    }
    uint16_t ts = now_ts();
    uint32_t irq = save_and_disable_interrupts();
    uint32_t head = s->tx_head;
    uint32_t next = (head + 1) & TX_MASK;
    if (next == s->tx_tail) {
        restore_interrupts(irq);
        s->stats.tx_dropped++;
        return -1;
    }
    s->tx[head].p[0] = cin & 0x0F;
    s->tx[head].p[1] = b1;
    s->tx[head].p[2] = b2;
    s->tx[head].p[3] = b3;
    s->tx[head].ts = ts;
    s->tx_head = next;
    restore_interrupts(irq);
    s->stats.tx_messages++;
    picoruby_btstack_request(&s_client);
    return 0;
}

int BLE_MIDI_HOST_dev_bytes_available(int slot)
{
    slot_t *s = slot_at(slot);
    if (s == NULL || s->rx == NULL) return 0;
    return midi_timed_ring_bytes_due(s->rx);
}

int BLE_MIDI_HOST_dev_read_packet(int slot, uint8_t *buf, size_t maxlen)
{
    slot_t *s = slot_at(slot);
    if (s == NULL || s->rx == NULL) return 0;
    return midi_timed_ring_read(s->rx, buf, maxlen);
}

bool BLE_MIDI_HOST_dev_read_now(int slot, uint8_t pkt[4], int64_t *sent_us)
{
    slot_t *s = slot_at(slot);
    if (s == NULL || s->rx == NULL) return false;
    return midi_timed_ring_pop_now(s->rx, pkt, sent_us);
}

void BLE_MIDI_HOST_set_rx_latency(int32_t us)
{
    if (us < -1) us = -1;
    if (us > 100000) us = 100000;
    s_rx_latency = us;
}

int32_t BLE_MIDI_HOST_rx_latency_setting(void) { return s_rx_latency; }

static bool contains_ci(const char *hay, const char *needle)
{
    size_t n = strlen(needle);
    if (n == 0) return true;
    for (; *hay; hay++) {
        size_t i = 0;
        while (i < n && hay[i] && tolower((unsigned char)hay[i]) == tolower((unsigned char)needle[i])) i++;
        if (i == n) return true;
    }
    return false;
}

int BLE_MIDI_HOST_find(const char *name)
{
    if (s_slots == NULL || name == NULL) return -1;
    for (int i = 0; i < BLE_MIDI_HOST_MAX_DEVICES; i++) {
        if (s_slots[i].status == BLE_MIDI_HOST_SLOT_CONNECTED && contains_ci(s_slots[i].name, name)) return i;
    }
    return -1;
}

#else  /* !BLE_MIDI_HOST_ENABLED */

int  BLE_MIDI_HOST_init(void) { return -1; }
bool BLE_MIDI_HOST_available(void) { return false; }
int  BLE_MIDI_HOST_enable(bool on) { (void)on; return -1; }
bool BLE_MIDI_HOST_is_enabled(void) { return false; }
bool BLE_MIDI_HOST_is_ready(void) { return false; }
void BLE_MIDI_HOST_set_auto_connect(bool on) { (void)on; }
bool BLE_MIDI_HOST_auto_connect(void) { return false; }
int  BLE_MIDI_HOST_scan_start(uint32_t duration_ms) { (void)duration_ms; return -1; }
void BLE_MIDI_HOST_scan_stop(void) {}
bool BLE_MIDI_HOST_scanning(void) { return false; }
int  BLE_MIDI_HOST_scan_results(ble_midi_peer_t *out, int max) { (void)out; (void)max; return 0; }
int  BLE_MIDI_HOST_connect(const uint8_t addr[6], uint8_t addr_type) { (void)addr; (void)addr_type; return -1; }
void BLE_MIDI_HOST_disconnect(int slot) { (void)slot; }
int  BLE_MIDI_HOST_known(ble_midi_peer_t *out, int max) { (void)out; (void)max; return 0; }
int  BLE_MIDI_HOST_forget(const uint8_t addr[6]) { (void)addr; return -1; }
void BLE_MIDI_HOST_set_rx_latency(int32_t us) { (void)us; }
int32_t BLE_MIDI_HOST_rx_latency_setting(void) { return 0; }
int  BLE_MIDI_HOST_dev_status(int slot) { (void)slot; return BLE_MIDI_HOST_SLOT_FREE; }
midi_tmask_t BLE_MIDI_HOST_dev_bit(int slot) { (void)slot; return 0; }
bool BLE_MIDI_HOST_dev_connected(int slot) { (void)slot; return false; }
int  BLE_MIDI_HOST_dev_info(int slot, ble_midi_peer_t *out) { (void)slot; (void)out; return -1; }
void BLE_MIDI_HOST_dev_stats(int slot, ble_midi_host_stats_t *out) { (void)slot; if (out) memset(out, 0, sizeof(*out)); }
int  BLE_MIDI_HOST_dev_send_packet(int slot, uint8_t cable, uint8_t cin, uint8_t b1, uint8_t b2, uint8_t b3)
{
    (void)slot; (void)cable; (void)cin; (void)b1; (void)b2; (void)b3;
    return -1;
}
int  BLE_MIDI_HOST_dev_bytes_available(int slot) { (void)slot; return 0; }
int  BLE_MIDI_HOST_dev_read_packet(int slot, uint8_t *buf, size_t maxlen) { (void)slot; (void)buf; (void)maxlen; return 0; }
bool BLE_MIDI_HOST_dev_read_now(int slot, uint8_t pkt[4], int64_t *sent_us) { (void)slot; (void)pkt; (void)sent_us; return false; }
int  BLE_MIDI_HOST_find(const char *name) { (void)name; return -1; }

#endif /* BLE_MIDI_HOST_ENABLED */
