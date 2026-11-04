#include <Arduino.h>
#include <Wire.h>
#include <FlightKernel.h>

/*------------------------------------------------------------------------
TIMING CONFIGURATION
------------------------------------------------------------------------*/
#define IMU_INTERVAL_TICKS        ( 1 )     /* serviced at 50 Hz              */
#define BARO_INTERVAL_TICKS       ( 5 )     /* serviced at 10 Hz              */
#define TELEMETRY_INTERVAL_TICKS  ( 50 )    /* 1 s                            */
#define STATUS_INTERVAL_TICKS     ( 250 )   /* 5 s                            */
#define SERIAL_WAIT_MS            ( 3000 )
#define I2C_CLOCK_HZ              ( 400000 )  /* the ICM-20948 needs exactly this */


/*------------------------------------------------------------------------
STATS
------------------------------------------------------------------------*/
static LatestValue sequence;
static uint32_t    packetsBuilt = 0;
static uint32_t    packetsFailed = 0;
static bool        kernelOk = false;


/*------------------------------------------------------------------------
SENSORS
------------------------------------------------------------------------*/
static I2CBus barometerBus( Wire, 0x77 ); // LCD: I think I2CDevice would be a better type name for this since we are specifying address.
static I2CBus imuBus( Wire, 0x69 );
static I2CBus magnetometerBus( Wire, 0x0C ); // LCD: I think the sensor constructor should do this.

static Bmp390 barometer( barometerBus, "baro");
static Icm20948 imu( imuBus, "imu", ICM20948_16G, ICM20948_2000DPS );
static Icm20948Mag magnetometer( magnetometerBus, "mag" );

static SensorEntry sensors[] = { // LCD: can this be constexpr?
  { &imu,           IMU_INTERVAL_TICKS  }, //LCD: maybe add .logAllReadings("imu")
  { &barometer,     BARO_INTERVAL_TICKS },
  { &magnetometer,  IMU_INTERVAL_TICKS  },

}; /* sensors */


/*------------------------------------------------------------------------
DATA PACKETS
------------------------------------------------------------------------*/
static constexpr PacketField TELEMETRY_FIELDS[] = {
  field<float>( barometer.pressure ).maxAge( 100 ),
  field<float>( barometer.temperature ).maxAge( 100 ).scaledBy( 100 ),
  field<float>( imu.accel[0] ).maxAge( 10 ),
  field<float>( imu.accel[1] ).maxAge( 10 ),
  field<float>( imu.accel[2] ).maxAge( 10 ),
  field<float>( magnetometer.field[0] ).maxAge( 10 ),
  field<float>( magnetometer.field[1] ).maxAge( 10 ),
  field<float>( magnetometer.field[2] ).maxAge( 10 )

}; /* TELEMETRY_FIELDS */

static constexpr PacketConfig TELEMETRY = packet_config( TELEMETRY_FIELDS, WITH_CRC, STALE_FAIL );
static PacketLog telemetryLog = { "telem", &TELEMETRY };
static PacketLog* const PACKET_LOGS[] = { &telemetryLog }; // LCD: wtf type is this
// LCD: these three felt redundant


/*------------------------------------------------------------------------
TASKS
------------------------------------------------------------------------*/
static void telemetry_task( void* ) {
  static uint16_t n = 0;
  sequence.write( n++, get_mission_tick() );

  uint8_t out[ packet_size( TELEMETRY ) ];
  size_t  len;
  PacketError result = build_packet( TELEMETRY, get_mission_tick(), out, sizeof( out ), &len );
  if ( result == PACKET_OK ) {
    packetsBuilt++;
    log_packet( telemetryLog, get_mission_tick(), out, len );
    /* a real project also hands out/len to its radio here */
  } else {
    packetsFailed++;
  }

} /* telemetry_task() */


static void status_task( void* ) {
  Serial.print( "tick " );
  Serial.print( get_mission_tick() );
  Serial.print( "  kernel " );
  Serial.print( kernelOk ? "OK" : "FAILED" );
  for ( size_t i = 0; i < ARRAY_LEN( sensors ); i++ ) {
    Serial.print( "  " );
    Serial.print( sensors[i].driver->name() );
    Serial.print( sensors[i].offline ? " OFFLINE" : " online" );
  }
  Serial.print( "  imu " );
  Serial.print( imu.accel[0].value() );
  Serial.print( "," );
  Serial.print( imu.accel[1].value() );
  Serial.print( "," );
  Serial.print( imu.accel[2].value() );
  Serial.print( "  baro " );
  Serial.print( barometer.pressure.value() );
  Serial.print( "," );
  Serial.print( barometer.temperature.value() );
  Serial.print( "  packets " );
  Serial.print( packetsBuilt );
  Serial.print( "/" );
  Serial.print( packetsFailed );
  Serial.print( " failed  dropped records " );
  Serial.print( log_dropped_records() );
  Serial.print( "  dropped tasks " );
  Serial.print( dropped_tasks() );
  Serial.print( "  max flush " );
  Serial.print( log_max_flush_us() );
  Serial.println( " us" );

} /* status_task() */


/*------------------------------------------------------------------------
JOBS
------------------------------------------------------------------------*/
/* these print over Serial, which can exceed the default budget: record that, but keep them running */
static IntervalJob telemetryJob( "telem", telemetry_task, TELEMETRY_INTERVAL_TICKS, 0, nullptr, FailurePolicy().neverDisable() );
static IntervalJob statusJob( "status", status_task, STATUS_INTERVAL_TICKS, 0, nullptr, FailurePolicy().neverDisable() );
/* sensor jobs are automatically created by the kernel */
static Job* const  JOBS[] = { &telemetryJob, &statusJob };


/*------------------------------------------------------------------------
PROCESSES
------------------------------------------------------------------------*/
static constexpr MissionConfig MISSION = {
  JOBS, ARRAY_LEN( JOBS ),
  sensors, ARRAY_LEN( sensors ),
  PACKET_LOGS, ARRAY_LEN( PACKET_LOGS )

}; /* MISSION */


void setup() {
  Serial.begin( 115200 );
  while ( !Serial && millis() < SERIAL_WAIT_MS ) {}
  kernelOk = init_i2c_port( Wire, I2C_CLOCK_HZ );
  kernelOk &= init_flight_kernel(MISSION);

  Serial.println( kernelOk ? "Kernel init OK!!!" : "Kernel init FAILED" );
  Serial.print( "imu source id " );
  Serial.print( sensors[0].logSourceId );
  Serial.print( ", baro source id " );
  Serial.print( sensors[1].logSourceId );
  Serial.print( ", mag source id " );
  Serial.println( sensors[2].logSourceId );

} /* setup() */


void loop() {
  run_kernel_processes();
  
} /* loop()*/
