/*
 * xncp_common_commands.c
 *
 * Common XNCP command handlers for all coordinators
 */

#include "xncp_common_commands.h"
#include "xncp_types.h"
#include "xncp_config.h"
#include "tx_power.h"
#include "ezsp-enum.h"
#include "em_usart.h"
#include "random.h"
#include "stack/include/stack-info.h"

#if defined(SL_CATALOG_IOSTREAM_EUSART_PRESENT)
#include "sl_iostream_eusart.h"
#include "sl_iostream_eusart_vcom_config.h"
#elif defined(SL_CATALOG_IOSTREAM_USART_PRESENT)
#include "sl_iostream_usart_vcom_config.h"
#endif

#include <string.h>

#ifdef SL_COMPONENT_CATALOG_PRESENT
#include "sl_component_catalog.h"
#endif

// The return hop filter needs the packet handoff component and the Simplicity
// SDK stack API
#if defined(STACK_TYPES_HEADER) && defined(SL_CATALOG_ZIGBEE_PACKET_HANDOFF_PRESENT)
#define XNCP_RETURN_HOP_FILTER_PRESENT
#endif

#define BUILD_UINT16(low, high) (((uint16_t)(low)) | ((uint16_t)(high) << 8))

#define XNCP_SEND_UNICAST_FLAG_EXTENDED_TIMEOUT (1 << 0)
#define XNCP_SEND_UNICAST_FLAG_SOURCE_ROUTE     (1 << 1)

typedef enum {
  XNCP_FLOW_CONTROL_TYPE_SOFTWARE = 0x00,
  XNCP_FLOW_CONTROL_TYPE_HARDWARE = 0x01,
} XncpFlowControlType;

typedef enum {
  ROUTE_ACTIVE = 0,
  ROUTE_BEING_DISCOVERED = 1,
  ROUTE_UNUSED = 3,
  ROUTE_VALIDATING = 4
} RouteStatus;

typedef struct ManualSourceRoute {
  bool active;
  uint16_t destination;
  uint8_t num_relays;
  uint16_t relays[XNCP_MAX_SOURCE_ROUTE_RELAY_COUNT];
} ManualSourceRoute;

static ManualSourceRoute manual_source_routes[XNCP_MANUAL_SOURCE_ROUTE_TABLE_SIZE];

#ifdef XNCP_RETURN_HOP_FILTER_PRESENT
#define XNCP_RETURN_HOP_NONE 0xFFFF

// "Route requests originated by `originator` are only heard when the copy was
// transmitted by `hop`". The stack answers the cheapest copy it hears, so this
// decides the last hop of the route the originator gets back to us.
typedef struct ReturnHopFilter {
  bool active;
  uint16_t originator;
  uint16_t hop;
  uint16_t accepted;
  uint16_t dropped;
  uint16_t last_dropped_hop;
} ReturnHopFilter;

static ReturnHopFilter return_hop_filters[XNCP_RETURN_HOP_TABLE_SIZE];
static uint8_t return_hop_filter_count = 0;

// "Route request copies transmitted by `hop` are not heard, whoever searches".
// No device then gets a route back to us that ends with this hop. The hop's own
// searches are still heard.
typedef struct DeniedHop {
  bool active;
  uint16_t hop;
  uint16_t dropped;
} DeniedHop;

static DeniedHop denied_hops[XNCP_DENIED_HOP_TABLE_SIZE];
static uint8_t denied_hop_count = 0;

// Internal stack function (stack/routing/zigbee/route-error.h)
extern void sli_zigbee_send_route_error_payload(sl_802154_short_addr_t destination,
                                                sl_802154_short_addr_t target,
                                                uint8_t errorCode,
                                                uint8_t *payload,
                                                uint8_t payload_len);
#endif

// External references to EmberZNet internal tables
extern sli_zigbee_route_table_entry_t sli_zigbee_route_table[];
extern uint8_t sli_zigbee_route_table_size;
extern uint8_t sli_zigbee_address_table_size;
extern uint8_t addressCacheSize;  // Trust center address cache, at the end of the address table

//------------------------------------------------------------------------------
// Forward declarations
//------------------------------------------------------------------------------

static bool handle_set_source_route(xncp_context_t *ctx);
static bool handle_get_mfg_token_override(xncp_context_t *ctx);
static bool handle_get_build_string(xncp_context_t *ctx);
static bool handle_get_flow_control_type(xncp_context_t *ctx);
static bool handle_get_chip_info(xncp_context_t *ctx);
static bool handle_set_route_table_entry(xncp_context_t *ctx);
static bool handle_get_route_table_entry(xncp_context_t *ctx);
static bool handle_get_tx_power_info(xncp_context_t *ctx);
static bool handle_send_unicast(xncp_context_t *ctx);
#ifdef XNCP_RETURN_HOP_FILTER_PRESENT
static bool handle_set_return_hop(xncp_context_t *ctx);
static bool handle_get_return_hop(xncp_context_t *ctx);
static bool handle_set_denied_hop(xncp_context_t *ctx);
static bool handle_get_denied_hop(xncp_context_t *ctx);
static bool handle_send_route_error(xncp_context_t *ctx);
#endif

//------------------------------------------------------------------------------
// Command table
//------------------------------------------------------------------------------

const xncp_command_def_t xncp_common_commands[] = {
    {0x0001, handle_set_source_route},
    {0x0002, handle_get_mfg_token_override},
    {0x0003, handle_get_build_string},
    {0x0004, handle_get_flow_control_type},
    {0x0005, handle_get_chip_info},
    {0x0006, handle_set_route_table_entry},
    {0x0007, handle_get_route_table_entry},
    {0x0008, handle_get_tx_power_info},
    {0x0009, handle_send_unicast},
#ifdef XNCP_RETURN_HOP_FILTER_PRESENT
    {0x0F01, handle_set_return_hop},
    {0x0F02, handle_get_return_hop},
    {0x0F03, handle_send_route_error},
    {0x0F04, handle_set_denied_hop},
    {0x0F05, handle_get_denied_hop},
#endif
    {0, NULL}  // sentinel
};

//------------------------------------------------------------------------------
// Initialization
//------------------------------------------------------------------------------

// SDK init callback
void xncp_common_init(uint8_t init_level)
{
    (void)init_level;
    for (uint8_t i = 0; i < XNCP_MANUAL_SOURCE_ROUTE_TABLE_SIZE; i++) {
        manual_source_routes[i].active = false;
    }

#ifdef XNCP_RETURN_HOP_FILTER_PRESENT
    for (uint8_t i = 0; i < XNCP_RETURN_HOP_TABLE_SIZE; i++) {
        return_hop_filters[i].active = false;
    }
    return_hop_filter_count = 0;
    for (uint8_t i = 0; i < XNCP_DENIED_HOP_TABLE_SIZE; i++) {
        denied_hops[i].active = false;
    }
    denied_hop_count = 0;
#endif
}

//------------------------------------------------------------------------------
// Multicast override (XNCP_FEATURE_MEMBER_OF_ALL_GROUPS)
//------------------------------------------------------------------------------

bool __wrap_sli_zigbee_am_multicast_member(xncp_multicast_id_t multicastId)
{
    (void)multicastId;
    // Ignore all binding and multicast table logic, we want all group packets
    return true;
}

//------------------------------------------------------------------------------
// Source route management (XNCP_FEATURE_MANUAL_SOURCE_ROUTE)
//------------------------------------------------------------------------------

static ManualSourceRoute* get_manual_source_route(xncp_node_id_t destination)
{
    for (uint8_t i = 0; i < XNCP_MANUAL_SOURCE_ROUTE_TABLE_SIZE; i++) {
        if (manual_source_routes[i].active &&
            manual_source_routes[i].destination == destination) {
            return &manual_source_routes[i];
        }
    }
    return NULL;
}

static sli_zigbee_route_table_entry_t* find_free_routing_table_entry(xncp_node_id_t destination)
{
    uint8_t index = 0xFF;
    sli_zigbee_route_table_entry_t *route_table_entry = NULL;

    for (uint8_t i = 0; i < sli_zigbee_route_table_size; i++) {
        route_table_entry = &sli_zigbee_route_table[i];

        if (route_table_entry->destination == destination) {
            return route_table_entry;
        } else if (route_table_entry->status == ROUTE_UNUSED) {
            index = i;
            continue;
        }
    }

    if (index == 0xFF) {
        index = xncp_get_pseudo_random_number() % sli_zigbee_route_table_size;
    }

    return &sli_zigbee_route_table[index];
}

// Callback registered via template_contribution
void nc_zigbee_override_append_source_route(uint16_t destination,
                                             void *header,
                                             bool *consumed)
{
    xncp_message_buffer_t *msg_header = (xncp_message_buffer_t *)header;
    ManualSourceRoute *route = get_manual_source_route(destination);

    if (route == NULL) {
        *consumed = false;
        return;
    }

    // The stack also calls this with a NULL header, only to size a frame (e.g. when
    // it answers a Mgmt_Lqi_req or Mgmt_Rtg_req itself). There is nothing to append
    // to, and the route must stay available for the real send.
    if (msg_header == NULL) {
        *consumed = false;
        return;
    }

    *consumed = true;

    // Empty source routes are invalid according to the spec
    if (route->num_relays == 0) {
        // Add a fake route to the routing table to help EmberZNet just send the packet
        sli_zigbee_route_table_entry_t *route_table_entry = find_free_routing_table_entry(route->destination);
        route_table_entry->destination = route->destination;
        route_table_entry->nextHop = route->destination;
        route_table_entry->status = ROUTE_ACTIVE;
        route_table_entry->cost = 0;
        route_table_entry->networkIndex = 0;
        return;
    }

    uint8_t relay_index = route->num_relays - 1;

    route->active = false;  // Disable the route after a single use

    xncp_append_to_linked_buffers(*msg_header, &route->num_relays, 1);
    xncp_append_to_linked_buffers(*msg_header, &relay_index, 1);

    for (uint8_t i = 0; i < route->num_relays; i++) {
        xncp_append_to_linked_buffers(*msg_header, (uint8_t*)&route->relays[route->num_relays - i - 1], 2);
    }
}

static void install_manual_source_route(uint16_t node_id,
                                        const uint8_t *relay_bytes,
                                        uint8_t num_relays)
{
    uint8_t insertion_index = xncp_get_pseudo_random_number() % XNCP_MANUAL_SOURCE_ROUTE_TABLE_SIZE;

    for (uint8_t i = 0; i < XNCP_MANUAL_SOURCE_ROUTE_TABLE_SIZE; i++) {
        ManualSourceRoute *route = &manual_source_routes[i];

        if (route->active == false) {
            insertion_index = i;
        } else if (route->destination == node_id) {
            insertion_index = i;
            break;
        }
    }

    ManualSourceRoute *route = &manual_source_routes[insertion_index];

    for (uint8_t i = 0; i < num_relays; i++) {
        route->relays[i] = BUILD_UINT16(relay_bytes[2 * i + 0], relay_bytes[2 * i + 1]);
    }

    route->destination = node_id;
    route->num_relays = num_relays;
    route->active = true;
}

static bool handle_set_source_route(xncp_context_t *ctx)
{
    if ((ctx->payload_length < 2) || (ctx->payload_length % 2 != 0)) {
        *ctx->status = XNCP_STATUS_BAD_ARGUMENT;
        return true;
    }

    uint8_t num_relays = (ctx->payload_length - 2) / 2;

    if (num_relays > XNCP_MAX_SOURCE_ROUTE_RELAY_COUNT) {
        *ctx->status = XNCP_STATUS_BAD_ARGUMENT;
        return true;
    }

    uint16_t node_id = BUILD_UINT16(ctx->payload[0], ctx->payload[1]);
    install_manual_source_route(node_id, ctx->payload + 2, num_relays);

    *ctx->status = XNCP_STATUS_OK;
    return true;
}

//------------------------------------------------------------------------------
// Route table management (XNCP_FEATURE_RESTORE_ROUTE_TABLE)
//------------------------------------------------------------------------------

static bool handle_set_route_table_entry(xncp_context_t *ctx)
{
    if (ctx->payload_length != 7) {
        *ctx->status = XNCP_STATUS_BAD_ARGUMENT;
        return true;
    }

    uint8_t route_table_index = ctx->payload[0];
    if (route_table_index >= sli_zigbee_route_table_size) {
        *ctx->status = XNCP_STATUS_BAD_ARGUMENT;
        return true;
    }

    sli_zigbee_route_table_entry_t *entry = &sli_zigbee_route_table[route_table_index];
    entry->destination = BUILD_UINT16(ctx->payload[1], ctx->payload[2]);
    entry->nextHop = BUILD_UINT16(ctx->payload[3], ctx->payload[4]);
    entry->status = ctx->payload[5];
    entry->cost = ctx->payload[6];
    entry->networkIndex = 0;

    *ctx->status = XNCP_STATUS_OK;
    return true;
}

static bool handle_get_route_table_entry(xncp_context_t *ctx)
{
    if (ctx->payload_length != 1) {
        *ctx->status = XNCP_STATUS_BAD_ARGUMENT;
        return true;
    }

    uint8_t route_table_index = ctx->payload[0];
    if (route_table_index >= sli_zigbee_route_table_size) {
        *ctx->status = XNCP_STATUS_BAD_ARGUMENT;
        return true;
    }

    sli_zigbee_route_table_entry_t *entry = &sli_zigbee_route_table[route_table_index];

    ctx->reply[(*ctx->reply_length)++] = (entry->destination & 0x00FF) >> 0;
    ctx->reply[(*ctx->reply_length)++] = (entry->destination & 0xFF00) >> 8;

    ctx->reply[(*ctx->reply_length)++] = (entry->nextHop & 0x00FF) >> 0;
    ctx->reply[(*ctx->reply_length)++] = (entry->nextHop & 0xFF00) >> 8;

    ctx->reply[(*ctx->reply_length)++] = entry->status;
    ctx->reply[(*ctx->reply_length)++] = entry->cost;

    *ctx->status = XNCP_STATUS_OK;
    return true;
}

//------------------------------------------------------------------------------
// Token and info commands
//------------------------------------------------------------------------------

static bool handle_get_mfg_token_override(xncp_context_t *ctx)
{
    if (ctx->payload_length != 1) {
        *ctx->status = XNCP_STATUS_BAD_ARGUMENT;
        return true;
    }

    uint8_t token_id = ctx->payload[0];
    char *override_value;

    switch (token_id) {
        case SL_ZIGBEE_EZSP_MFG_STRING:
            override_value = XNCP_MFG_MANUF_NAME;
            break;

        case SL_ZIGBEE_EZSP_MFG_BOARD_NAME:
            override_value = XNCP_MFG_BOARD_NAME;
            break;

        default:
            *ctx->status = XNCP_STATUS_NOT_FOUND;
            return true;
    }

    uint8_t value_length = strlen(override_value);
    memcpy(ctx->reply + *ctx->reply_length, override_value, value_length);
    *ctx->reply_length += value_length;

    *ctx->status = XNCP_STATUS_OK;
    return true;
}

static bool handle_get_build_string(xncp_context_t *ctx)
{
    uint8_t value_length = strlen(XNCP_BUILD_STRING);
    memcpy(ctx->reply + *ctx->reply_length, XNCP_BUILD_STRING, value_length);
    *ctx->reply_length += value_length;

    *ctx->status = XNCP_STATUS_OK;
    return true;
}

static bool handle_get_flow_control_type(xncp_context_t *ctx)
{
    XncpFlowControlType flow_control_type;

    switch (XNCP_FLOW_CONTROL_TYPE) {
        case usartHwFlowControlCtsAndRts:
            flow_control_type = XNCP_FLOW_CONTROL_TYPE_HARDWARE;
            break;

        case usartHwFlowControlNone:
        default:
            flow_control_type = XNCP_FLOW_CONTROL_TYPE_SOFTWARE;
            break;
    }

    ctx->reply[(*ctx->reply_length)++] = (uint8_t)(flow_control_type & 0xFF);

    *ctx->status = XNCP_STATUS_OK;
    return true;
}

static bool handle_get_chip_info(xncp_context_t *ctx)
{
    // RAM size
    ctx->reply[(*ctx->reply_length)++] = (uint8_t)((RAM_MEM_SIZE >>  0) & 0xFF);
    ctx->reply[(*ctx->reply_length)++] = (uint8_t)((RAM_MEM_SIZE >>  8) & 0xFF);
    ctx->reply[(*ctx->reply_length)++] = (uint8_t)((RAM_MEM_SIZE >> 16) & 0xFF);
    ctx->reply[(*ctx->reply_length)++] = (uint8_t)((RAM_MEM_SIZE >> 24) & 0xFF);

    // Part number
    uint8_t value_length = strlen(PART_NUMBER);
    ctx->reply[(*ctx->reply_length)++] = value_length;

    memcpy(ctx->reply + *ctx->reply_length, PART_NUMBER, value_length);
    *ctx->reply_length += value_length;

    *ctx->status = XNCP_STATUS_OK;
    return true;
}


static bool handle_get_tx_power_info(xncp_context_t *ctx)
{
    if (ctx->payload_length != 2) {
      *ctx->status = XNCP_STATUS_BAD_ARGUMENT;
      return true;
    }

    CountryTxPower result;
    get_tx_power_for_country(ctx->payload[0], ctx->payload[1], &result);

    *ctx->status = XNCP_STATUS_OK;
    ctx->reply[(*ctx->reply_length)++] = (uint8_t)result.recommended_power_dbm;
    ctx->reply[(*ctx->reply_length)++] = (uint8_t)result.max_power_dbm;

    return true;
}

//------------------------------------------------------------------------------
// Combined send (XNCP_FEATURE_COMBINED_SEND)
//------------------------------------------------------------------------------

// Creates an address table entry for the device, reusing its existing slot if the
// stack has since marked the node ID unknown, else the first unused application slot,
// else replacing one round-robin. The trust center address cache occupies the last
// `addressCacheSize` entries and is managed by the stack, so it is never touched.
static void add_address_table_entry(uint8_t *eui64, uint16_t node_id)
{
    static uint8_t cursor = 0;
    uint8_t app_entries = sli_zigbee_address_table_size - addressCacheSize;
    uint8_t unused_index = 0xFF;

    if (app_entries == 0) {
        return;
    }

    for (uint8_t index = 0; index < app_entries; index++) {
        sl_802154_short_addr_t existing_node_id;
        sl_802154_long_addr_t existing_eui64;
        sl_zigbee_get_address_table_info(index, &existing_node_id, existing_eui64);

        if (memcmp(existing_eui64, eui64, EUI64_SIZE) == 0) {
            sl_zigbee_set_address_table_info(index, eui64, node_id);
            return;
        }

        if ((unused_index == 0xFF) && (existing_node_id == SL_ZIGBEE_TABLE_ENTRY_UNUSED_NODE_ID)) {
            unused_index = index;
        }
    }

    if (unused_index != 0xFF) {
        sl_zigbee_set_address_table_info(unused_index, eui64, node_id);
        return;
    }

    sl_zigbee_set_address_table_info(cursor, eui64, node_id);
    cursor = (cursor + 1) % app_entries;
}

// Mirrors the host `set_extended_timeout` logic locally: skip if already set,
// otherwise set it, creating an address table entry first if none exists.
static void apply_extended_timeout(uint8_t *eui64, uint16_t node_id, bool extended_timeout)
{
    bool current = (sl_zigbee_get_extended_timeout(eui64) == SL_STATUS_OK);
    if (current == extended_timeout) {
        return;
    }

    sl_802154_short_addr_t existing_node_id;
    if ((sl_zigbee_lookup_node_id_by_eui64(eui64, &existing_node_id) == SL_STATUS_OK)
        && (existing_node_id != SL_ZIGBEE_TABLE_ENTRY_UNUSED_NODE_ID)) {
        sl_zigbee_set_extended_timeout(eui64, extended_timeout);
        return;
    }

    // No address table entry exists; create one so the timeout sticks
    add_address_table_entry(eui64, node_id);
    sl_zigbee_set_extended_timeout(eui64, extended_timeout);
}

static bool handle_send_unicast(xncp_context_t *ctx)
{
    uint8_t *p = ctx->payload;
    uint8_t *end = ctx->payload + ctx->payload_length;

    // flags(1) + destination(2) + aps_frame(11) + message_tag(1)
    if ((end - p) < 15) {
        *ctx->status = XNCP_STATUS_BAD_ARGUMENT;
        return true;
    }

    uint8_t flags = *p++;

    sl_802154_short_addr_t destination = BUILD_UINT16(p[0], p[1]);
    p += 2;

    sl_zigbee_aps_frame_t aps_frame;
    aps_frame.profileId = BUILD_UINT16(p[0], p[1]); p += 2;
    aps_frame.clusterId = BUILD_UINT16(p[0], p[1]); p += 2;
    aps_frame.sourceEndpoint = *p++;
    aps_frame.destinationEndpoint = *p++;
    aps_frame.options = BUILD_UINT16(p[0], p[1]); p += 2;
    aps_frame.groupId = BUILD_UINT16(p[0], p[1]); p += 2;
    aps_frame.sequence = *p++;
    aps_frame.radius = 0;

    uint8_t message_tag = *p++;

    if (flags & XNCP_SEND_UNICAST_FLAG_EXTENDED_TIMEOUT) {
        if ((end - p) < 9) {
            *ctx->status = XNCP_STATUS_BAD_ARGUMENT;
            return true;
        }
        uint8_t *eui64 = p;
        p += 8;
        bool extended_timeout = (*p++ != 0);
        apply_extended_timeout(eui64, destination, extended_timeout);
    }

    if (flags & XNCP_SEND_UNICAST_FLAG_SOURCE_ROUTE) {
        if ((end - p) < 1) {
            *ctx->status = XNCP_STATUS_BAD_ARGUMENT;
            return true;
        }
        uint8_t num_relays = *p++;
        if ((num_relays > XNCP_MAX_SOURCE_ROUTE_RELAY_COUNT)
            || ((end - p) < (num_relays * 2))) {
            *ctx->status = XNCP_STATUS_BAD_ARGUMENT;
            return true;
        }
        install_manual_source_route(destination, p, num_relays);
        p += num_relays * 2;
    }

    uint8_t message_length = (uint8_t)(end - p);

    uint8_t aps_sequence = 0;
    sl_status_t status = sl_zigbee_send_unicast(SL_ZIGBEE_OUTGOING_DIRECT,
                                                destination, &aps_frame, message_tag,
                                                message_length, p, &aps_sequence);

    ctx->reply[(*ctx->reply_length)++] = (uint8_t)((status >>  0) & 0xFF);
    ctx->reply[(*ctx->reply_length)++] = (uint8_t)((status >>  8) & 0xFF);
    ctx->reply[(*ctx->reply_length)++] = (uint8_t)((status >> 16) & 0xFF);
    ctx->reply[(*ctx->reply_length)++] = (uint8_t)((status >> 24) & 0xFF);
    ctx->reply[(*ctx->reply_length)++] = aps_sequence;

    *ctx->status = XNCP_STATUS_OK;
    return true;
}
//------------------------------------------------------------------------------
// Return hop filter (XNCP_FEATURE_RETURN_HOP_FILTER)
//------------------------------------------------------------------------------

#ifdef XNCP_RETURN_HOP_FILTER_PRESENT

static ReturnHopFilter* get_return_hop_filter(uint16_t originator)
{
    for (uint8_t i = 0; i < XNCP_RETURN_HOP_TABLE_SIZE; i++) {
        if (return_hop_filters[i].active
            && return_hop_filters[i].originator == originator) {
            return &return_hop_filters[i];
        }
    }
    return NULL;
}

static DeniedHop* get_denied_hop(uint16_t hop)
{
    for (uint8_t i = 0; i < XNCP_DENIED_HOP_TABLE_SIZE; i++) {
        if (denied_hops[i].active && denied_hops[i].hop == hop) {
            return &denied_hops[i];
        }
    }
    return NULL;
}

// Called by the packet handoff component for every received frame, before the
// stack processes it. Only raw MAC frames are looked at: the MAC source (the
// device that transmitted this copy) is not available at the later stages.
//
// A route request is recognised from the unencrypted headers alone: a NWK
// command frame broadcast to all routers (0xFFFC) with a radius above one.
// The command id itself is encrypted at this stage. The other NWK commands
// broadcast to 0xFFFC (link status, link power delta) are sent with radius 1.
sl_zigbee_packet_action_t sl_zigbee_pre_incoming_packet_filter_cb(sl_zigbee_zigbee_packet_type_t packetType,
                                                                  uint8_t *packetData,
                                                                  uint8_t *size_p,
                                                                  void *data,
                                                                  uint8_t size_d)
{
    (void)data;
    (void)size_d;

    if ((packetType != SL_ZIGBEE_ZIGBEE_PACKET_TYPE_RAW_MAC)
        || ((return_hop_filter_count == 0) && (denied_hop_count == 0))) {
        return SL_ZIGBEE_ACCEPT_PACKET;
    }

    // MAC header (9 bytes with short addresses and PAN ID compression) followed
    // by the fixed part of the NWK header (8 bytes)
    if (*size_p < (9 + 8)) {
        return SL_ZIGBEE_ACCEPT_PACKET;
    }

    uint16_t mac_fcf = BUILD_UINT16(packetData[0], packetData[1]);

    // Data frame, PAN ID compression, short destination and source addresses
    if (((mac_fcf & 0x0007) != 0x0001)
        || ((mac_fcf & 0x0040) == 0)
        || ((mac_fcf & 0x0C00) != 0x0800)
        || ((mac_fcf & 0xC000) != 0x8000)) {
        return SL_ZIGBEE_ACCEPT_PACKET;
    }

    // MAC broadcast
    if (BUILD_UINT16(packetData[5], packetData[6]) != 0xFFFF) {
        return SL_ZIGBEE_ACCEPT_PACKET;
    }

    uint16_t mac_source = BUILD_UINT16(packetData[7], packetData[8]);
    const uint8_t *nwk = packetData + 9;
    uint16_t nwk_fcf = BUILD_UINT16(nwk[0], nwk[1]);

    // NWK command frame, broadcast to all routers, relayed further than one hop
    if (((nwk_fcf & 0x0003) != 0x0001)
        || (BUILD_UINT16(nwk[2], nwk[3]) != 0xFFFC)
        || (nwk[6] <= 1)) {
        return SL_ZIGBEE_ACCEPT_PACKET;
    }

    uint16_t originator = BUILD_UINT16(nwk[4], nwk[5]);

    // A denied hop's copies of other devices' searches are not heard; its own
    // search (it is the originator, not a hop) is
    if ((denied_hop_count != 0) && (mac_source != originator)) {
        DeniedHop *denied = get_denied_hop(mac_source);

        if (denied != NULL) {
            if (denied->dropped != 0xFFFF) {
                denied->dropped++;
            }
            return SL_ZIGBEE_DROP_PACKET;
        }
    }

    ReturnHopFilter *filter = get_return_hop_filter(originator);

    if (filter == NULL) {
        return SL_ZIGBEE_ACCEPT_PACKET;
    }

    if (mac_source == filter->hop) {
        if (filter->accepted != 0xFFFF) {
            filter->accepted++;
        }
        return SL_ZIGBEE_ACCEPT_PACKET;
    }

    if (filter->dropped != 0xFFFF) {
        filter->dropped++;
    }
    filter->last_dropped_hop = mac_source;
    return SL_ZIGBEE_DROP_PACKET;
}

// originator(2) + hop(2). A hop of 0xFFFF removes the filter; hop == originator
// accepts only the copy received from the originator itself (direct return).
static bool handle_set_return_hop(xncp_context_t *ctx)
{
    if (ctx->payload_length != 4) {
        *ctx->status = XNCP_STATUS_BAD_ARGUMENT;
        return true;
    }

    uint16_t originator = BUILD_UINT16(ctx->payload[0], ctx->payload[1]);
    uint16_t hop = BUILD_UINT16(ctx->payload[2], ctx->payload[3]);
    ReturnHopFilter *filter = get_return_hop_filter(originator);

    if (hop == XNCP_RETURN_HOP_NONE) {
        if (filter != NULL) {
            filter->active = false;
            return_hop_filter_count--;
        }
        *ctx->status = XNCP_STATUS_OK;
        return true;
    }

    if (filter == NULL) {
        for (uint8_t i = 0; i < XNCP_RETURN_HOP_TABLE_SIZE; i++) {
            if (!return_hop_filters[i].active) {
                filter = &return_hop_filters[i];
                break;
            }
        }

        // Table full
        if (filter == NULL) {
            *ctx->status = XNCP_STATUS_NOT_FOUND;
            return true;
        }

        return_hop_filter_count++;
    }

    filter->originator = originator;
    filter->hop = hop;
    filter->accepted = 0;
    filter->dropped = 0;
    filter->last_dropped_hop = XNCP_RETURN_HOP_NONE;
    filter->active = true;

    *ctx->status = XNCP_STATUS_OK;
    return true;
}

// originator(2) -> hop(2) + accepted(2) + dropped(2) + last_dropped_hop(2)
static bool handle_get_return_hop(xncp_context_t *ctx)
{
    if (ctx->payload_length != 2) {
        *ctx->status = XNCP_STATUS_BAD_ARGUMENT;
        return true;
    }

    ReturnHopFilter *filter = get_return_hop_filter(BUILD_UINT16(ctx->payload[0], ctx->payload[1]));

    if (filter == NULL) {
        *ctx->status = XNCP_STATUS_NOT_FOUND;
        return true;
    }

    const uint16_t values[] = {
        filter->hop, filter->accepted, filter->dropped, filter->last_dropped_hop
    };

    for (uint8_t i = 0; i < 4; i++) {
        ctx->reply[(*ctx->reply_length)++] = (uint8_t)((values[i] >> 0) & 0xFF);
        ctx->reply[(*ctx->reply_length)++] = (uint8_t)((values[i] >> 8) & 0xFF);
    }

    *ctx->status = XNCP_STATUS_OK;
    return true;
}

// hop(2) + denied(1). denied != 0 adds the hop to the denied list (and resets
// its counter), 0 removes it.
static bool handle_set_denied_hop(xncp_context_t *ctx)
{
    if (ctx->payload_length != 3) {
        *ctx->status = XNCP_STATUS_BAD_ARGUMENT;
        return true;
    }

    uint16_t hop = BUILD_UINT16(ctx->payload[0], ctx->payload[1]);
    DeniedHop *denied = get_denied_hop(hop);

    if (ctx->payload[2] == 0) {
        if (denied != NULL) {
            denied->active = false;
            denied_hop_count--;
        }
        *ctx->status = XNCP_STATUS_OK;
        return true;
    }

    if (denied == NULL) {
        for (uint8_t i = 0; i < XNCP_DENIED_HOP_TABLE_SIZE; i++) {
            if (!denied_hops[i].active) {
                denied = &denied_hops[i];
                break;
            }
        }

        // Table full
        if (denied == NULL) {
            *ctx->status = XNCP_STATUS_NOT_FOUND;
            return true;
        }

        denied_hop_count++;
    }

    denied->hop = hop;
    denied->dropped = 0;
    denied->active = true;

    *ctx->status = XNCP_STATUS_OK;
    return true;
}

// hop(2) -> dropped(2)
static bool handle_get_denied_hop(xncp_context_t *ctx)
{
    if (ctx->payload_length != 2) {
        *ctx->status = XNCP_STATUS_BAD_ARGUMENT;
        return true;
    }

    DeniedHop *denied = get_denied_hop(BUILD_UINT16(ctx->payload[0], ctx->payload[1]));

    if (denied == NULL) {
        *ctx->status = XNCP_STATUS_NOT_FOUND;
        return true;
    }

    ctx->reply[(*ctx->reply_length)++] = (uint8_t)((denied->dropped >> 0) & 0xFF);
    ctx->reply[(*ctx->reply_length)++] = (uint8_t)((denied->dropped >> 8) & 0xFF);

    *ctx->status = XNCP_STATUS_OK;
    return true;
}

// destination(2) + target(2) + error_code(1): send a NWK network status
// ("route error") command to `destination` about its route to `target`. A device
// told that its route failed forgets it and searches again on its next send.
static bool handle_send_route_error(xncp_context_t *ctx)
{
    if (ctx->payload_length != 5) {
        *ctx->status = XNCP_STATUS_BAD_ARGUMENT;
        return true;
    }

    sli_zigbee_send_route_error_payload(BUILD_UINT16(ctx->payload[0], ctx->payload[1]),
                                        BUILD_UINT16(ctx->payload[2], ctx->payload[3]),
                                        ctx->payload[4],
                                        NULL,
                                        0);

    *ctx->status = XNCP_STATUS_OK;
    return true;
}

#endif // XNCP_RETURN_HOP_FILTER_PRESENT
