import * as m from 'zigbee-herdsman-converters/lib/modernExtend';

export default {
    zigbeeModel: ['XIAO-PIR'],
    model: 'XIAO-PIR',
    vendor: 'SeeedDIY',
    description: 'XIAO ESP32-C6 PIR occupancy sensor',
    extend: [m.occupancy(), m.battery(), m.identify()],
};
