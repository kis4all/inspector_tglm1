/** \file
 * \brief Example code for Simple Open EtherCAT master for LS Mecapion L7NH Servo Drive
 *
 * Usage: simple_7 IFNAME1
 * IFNAME1 is the NIC interface name, e.g. 'eth0'
 *
 * This example properly controls LS Mecapion L7NH servo drive in cyclic synchronous torque control mode.
 * Corrected RPM calculation for 524288 encoder resolution.
 * Includes simple text-based GUI for real-time RPM display.
 */

#include "soem/soem.h"
#include "soem/ec_type.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <math.h>

/* CiA 402 standard object dictionary entries for servo drives */
#define OD_CONTROLWORD        0x6040  /* Control Word */
#define OD_STATUSWORD         0x6041  /* Status Word */
#define OD_MODES_OF_OPERATION 0x6060  /* Modes of Operation */
#define OD_MODES_OF_OPERATION_DISP 0x6061  /* Modes of Operation Display */
#define OD_TARGET_TORQUE      0x6071  /* Target Torque */
#define OD_TARGET_VELOCITY    0x60FF  /* Target Velocity */
#define OD_TORQUE_SLOPE       0x6087  /* Torque Slope */
#define OD_VELOCITY_ACTUAL_VALUE 0x606C /* Velocity Actual Value */
#define OD_TORQUE_ACTUAL_VALUE 0x6077 /* Torque Actual Value */
#define OD_DIGITAL_INPUTS     0x60FE  /* Digital Inputs/Outputs */

/* CiA 402 state machine control word values */
#define CW_SHUTDOWN           0x0006  /* 6: Shutdown */
#define CW_SWITCH_ON          0x0007  /* 7: Switch On */
#define CW_ENABLE_OPERATION   0x000F  /* 15: Enable Operation */
#define CW_FAULT_RESET        0x0080  /* Fault Reset */

/* CiA 402 operation modes */
#define MODE_NO_MODE          0x00
#define MODE_PROFILE_POSITION 0x01
#define MODE_VELOCITY         0x02
#define MODE_PROFILE_VELOCITY 0x03
#define MODE_PROFILE_TORQUE   0x04  /* Profile torque mode */
#define MODE_HOMING           0x06
#define MODE_INTERPOLATED_POSITION 0x07
#define MODE_CYCLIC_SYNC_POSITION 0x08
#define MODE_CYCLIC_SYNC_VELOCITY 0x09
#define MODE_CYCLIC_SYNC_TORQUE 0x0A  /* Cyclic synchronous torque mode */

/* Structure matching Python InputPdo */
typedef struct {
    uint16 statusword;
    int32 velocity_actual_value;  /* Note: Python has typo 'valocity' */
    int16 torque_actual_value;
    uint16 reserved_0x60B9;       /* 0x60B9 - Touch probe status */
    int32 reserved_0x60BA;        /* 0x60BA - Touch probe 1 positive edge position value */
    uint32 digital_inputs;
} InputPdo;

/* Structure matching Python OutputPdo */
typedef struct {
    int16 controlword;
    int32 target_velocity;
    int32 target_torque;          /* Note: Python uses int32, not int16 */
    uint32 digital_outputs;
} OutputPdo;

typedef struct
{
   ecx_contextt context;
   char *iface;
   uint8 group;
   int roundtrip_time;
   uint8 map[4096];
   int slave_count;
   time_t start_time;
   int32 user_target_torque;      /* User-specified target torque */
   double actual_rpm;             /* Actual RPM value for GUI */
} Fieldbus;

// Function to clear screen for text-based GUI
static void clear_screen()
{
    // Clear screen using ANSI escape codes (works in most terminals)
    printf("\033[2J\033[H");
    // On Windows, you might use system("cls"); instead
}

// Function to draw simple GUI
static void draw_gui(double actual_rpm, double target_torque, double torque_actual)
{
    clear_screen();
    
    printf("========================================\n");
    printf("    ETHERCAT SERVO MOTOR CONTROL         \n");
    printf("========================================\n\n");
    printf(" TARGET TORQUE: %8.1f %%\n", target_torque / 10.0);  // Convert to percentage
    printf(" ACTUAL TORQUE: %8.1f %%\n", torque_actual / 10.0);  // Convert to percentage
    printf(" ACTUAL RPM   : %8.1f RPM\n\n", actual_rpm);
    printf("----------------------------------------\n");
    printf(" REAL-TIME RPM DISPLAY\n");
    printf("----------------------------------------\n");
    
    // Draw a simple bar graph for RPM
    int bar_length = (int)(actual_rpm / 100.0);  // Scale for display
    if (bar_length > 50) bar_length = 50;  // Limit width
    if (bar_length < 0) bar_length = 0;
    
    printf(" RPM BAR: [");
    for (int i = 0; i < bar_length; i++) {
        printf("#");
    }
    for (int i = bar_length; i < 50; i++) {
        printf(" ");
    }
    printf("] %8.1f RPM\n", actual_rpm);
    
    printf("\n Press Ctrl+C to exit\n");
    printf("========================================\n");
}

static void
fieldbus_initialize(Fieldbus *fieldbus, char *iface)
{
   /* Let's start by 0-filling `fieldbus` to avoid surprises */
   memset(fieldbus, 0, sizeof(*fieldbus));

   fieldbus->iface = iface;
   fieldbus->group = 0;
   fieldbus->roundtrip_time = 0;
   fieldbus->start_time = 0;
   fieldbus->user_target_torque = 50;  /* Default value */
   fieldbus->actual_rpm = 0.0;
}

static int
fieldbus_roundtrip(Fieldbus *fieldbus)
{
   ecx_contextt *context;
   ec_timet start, end, diff;
   int wkc;

   context = &fieldbus->context;

   start = osal_current_time();
   ecx_send_processdata(context);
   wkc = ecx_receive_processdata(context, EC_TIMEOUTRET);
   end = osal_current_time();
   osal_time_diff(&start, &end, &diff);
   fieldbus->roundtrip_time = (int)(diff.tv_sec * 1000000 + diff.tv_nsec / 1000);

   return wkc;
}

/* Set the operation mode for the servo drive using SDO */
static boolean set_operation_mode(Fieldbus *fieldbus, uint16 slave, int8 mode)
{
   ecx_contextt *context = &fieldbus->context;
   int size = sizeof(mode);
   int wkc = ecx_SDOwrite(context, slave, OD_MODES_OF_OPERATION, 0, FALSE, size, &mode, EC_TIMEOUTRXM);
   
   if (wkc > 0) {
      printf("Successfully set operation mode to %d for slave %d\n", mode, slave);
      return TRUE;
   } else {
      printf("Failed to set operation mode for slave %d\n", slave);
      return FALSE;
   }
}

/* Set torque slope using SDO */
static boolean set_torque_slope(Fieldbus *fieldbus, uint16 slave, uint32 slope)
{
   ecx_contextt *context = &fieldbus->context;
   int size = sizeof(slope);
   int wkc = ecx_SDOwrite(context, slave, OD_TORQUE_SLOPE, 0, FALSE, size, &slope, EC_TIMEOUTRXM);
   
   if (wkc > 0) {
      printf("Successfully set torque slope to %u for slave %d\n", slope, slave);
      return TRUE;
   } else {
      printf("Failed to set torque slope for slave %d\n", slave);
      return FALSE;
   }
}

/* Set target torque using SDO */
static boolean set_target_torque_sdo(Fieldbus *fieldbus, uint16 slave, int16 torque)
{
   ecx_contextt *context = &fieldbus->context;
   int size = sizeof(torque);
   int wkc = ecx_SDOwrite(context, slave, OD_TARGET_TORQUE, 0, FALSE, size, &torque, EC_TIMEOUTRXM);
   
   if (wkc > 0) {
      printf("Successfully set target torque to %d for slave %d\n", torque, slave);
      return TRUE;
   } else {
      printf("Failed to set target torque via SDO for slave %d\n", slave);
      return FALSE;
   }
}

static boolean
fieldbus_start(Fieldbus *fieldbus)
{
   ecx_contextt *context;
   ec_groupt *grp;
   ec_slavet *slave;
   int i;

   context = &fieldbus->context;
   grp = context->grouplist + fieldbus->group;

   printf("Initializing SOEM on '%s'... ", fieldbus->iface);
   if (!ecx_init(context, fieldbus->iface))
   {
      printf("no socket connection\n");
      return FALSE;
   }
   printf("done\n");

   printf("Finding autoconfig slaves... ");
   if (ecx_config_init(context) <= 0)
   {
      printf("no slaves found\n");
      return FALSE;
   }
   printf("%d slaves found\n", context->slavecount);
   fieldbus->slave_count = context->slavecount;

   printf("Sequential mapping of I/O... ");
   ecx_config_map_group(context, fieldbus->map, fieldbus->group);
   printf("mapped %dO+%dI bytes from %d segments",
          grp->Obytes, grp->Ibytes, grp->nsegments);
   if (grp->nsegments > 1)
   {
      /* Show how slaves are distributed */
      for (i = 0; i < grp->nsegments; ++i)
      {
         printf("%s%d", i == 0 ? " (" : "+", grp->IOsegment[i]);
      }
      printf(" slaves)");
   }
   printf("\n");

   printf("Configuring distributed clock... ");
   ecx_configdc(context);
   printf("done\n");

   printf("Waiting for all slaves in safe operational... ");
   ecx_statecheck(context, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 4);
   if (ecx_statecheck(context, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE) == EC_STATE_SAFE_OP) {
       printf("SAFEOP_STATE\n");
   } else {
       printf("Failed to reach SAFEOP_STATE\n");
       return FALSE;
   }

   printf("Setting operational state... ");
   /* Act on slave 0 (a virtual slave used for broadcasting) */
   slave = context->slavelist;
   slave->state = EC_STATE_OPERATIONAL;
   ecx_writestate(context, 0);
   /* Poll the result ten times before giving up */
   for (i = 0; i < 10; ++i)
   {
      printf(".");
      fieldbus_roundtrip(fieldbus);
      ecx_statecheck(context, 0, EC_STATE_OPERATIONAL, EC_TIMEOUTSTATE / 10);
      if (slave->state == EC_STATE_OPERATIONAL)
      {
         printf(" all slaves are now operational\n");
         break;
      }
   }

   if (slave->state != EC_STATE_OPERATIONAL) {
       printf(" failed,");
       ecx_readstate(context);
       for (i = 1; i <= context->slavecount; ++i)
       {
          slave = context->slavelist + i;
          if (slave->state != EC_STATE_OPERATIONAL)
          {
             printf(" slave %d is 0x%04X (AL-status=0x%04X %s)",
                    i, slave->state, slave->ALstatuscode,
                    ec_ALstatuscode2string(slave->ALstatuscode));
          }
       }
       printf("\n");
       return FALSE;
   }

   /* Configure each servo drive for cyclic synchronous torque control */
   for (i = 1; i <= fieldbus->slave_count; i++) {
      printf("Configuring servo drive %d for cyclic synchronous torque control mode (mode %d)...\n", i, MODE_CYCLIC_SYNC_TORQUE);
      
      /* Set operation mode to cyclic synchronous torque control (0x0A) using SDO */
      if (!set_operation_mode(fieldbus, i, MODE_CYCLIC_SYNC_TORQUE)) {
         printf("Failed to set operation mode to cyclic synchronous torque for slave %d\n", i);
         continue;
      }
      
      /* Set profile velocity (this may be needed even in torque mode) */
      int32 profile_velocity = 3000000;  // As in Python script
      ecx_SDOwrite(context, i, OD_TARGET_VELOCITY, 0, FALSE, sizeof(profile_velocity), &profile_velocity, EC_TIMEOUTRXM);
      
      /* Set torque slope */
      uint32 torque_slope = 1000;  // As in Python script
      if (!set_torque_slope(fieldbus, i, torque_slope)) {
         printf("Failed to set torque slope for slave %d\n", i);
         continue;
      }
      
      /* Set initial target torque */
      int16 initial_torque = 375;  // As in Python script (50%)
      if (!set_target_torque_sdo(fieldbus, i, initial_torque)) {
         printf("Failed to set initial target torque for slave %d\n", i);
         continue;
      }
      
      printf("Servo drive %d is now configured for cyclic synchronous torque control mode\n", i);
      
      /* Execute state machine transitions in sequence: 6 -> 7 -> 15 via PDO */
      OutputPdo *output = (OutputPdo*)(grp->outputs);
      
      // Send shutdown command (6)
      output->controlword = CW_SHUTDOWN;
      output->target_torque = initial_torque;
      fieldbus_roundtrip(fieldbus);
      osal_usleep(10000);  // 10ms delay like Python
      
      // Send switch on command (7)
      output->controlword = CW_SWITCH_ON;
      fieldbus_roundtrip(fieldbus);
      osal_usleep(10000);  // 10ms delay like Python
      
      // Send enable operation command (15)
      output->controlword = CW_ENABLE_OPERATION;
      fieldbus_roundtrip(fieldbus);
      osal_usleep(10000);  // 10ms delay like Python
   }

   fieldbus->start_time = time(NULL);
   printf("Ready for continuous cyclic synchronous torque control.\n");
   return TRUE;
}

static void
fieldbus_stop(Fieldbus *fieldbus)
{
   ecx_contextt *context;
   ec_slavet *slave;
   int i;

   context = &fieldbus->context;
   /* Act on slave 0 (a virtual slave used for broadcasting) */
   slave = context->slavelist;

   /* Zero everything before stopping */
   if (context->grouplist[fieldbus->group].Obytes > 0) {
       memset(context->grouplist[fieldbus->group].outputs, 0, context->grouplist[fieldbus->group].Obytes);
       ecx_send_processdata(context);
       ecx_receive_processdata(context, EC_TIMEOUTRET);
   }

   printf("Requesting init state on all slaves... ");
   slave->state = EC_STATE_INIT;
   ecx_writestate(context, 0);
   printf("done\n");

   printf("Close socket... ");
   ecx_close(context);
   printf("done\n");
}

static boolean
fieldbus_dump(Fieldbus *fieldbus)
{
   ecx_contextt *context;
   ec_groupt *grp;
   int wkc, expected_wkc;

   context = &fieldbus->context;
   grp = context->grouplist + fieldbus->group;

   wkc = fieldbus_roundtrip(fieldbus);
   expected_wkc = grp->outputsWKC * 2 + grp->inputsWKC;
   if (wkc < expected_wkc)
   {
      printf("WKC mismatch (expected %d, got %d)\n", expected_wkc, wkc);
      return FALSE;
   }

   /* Access mapped process data for real-time control */
   // Our outputs are actually smaller: controlword(2) + target_velocity(4) + target_torque(4) + digital_outputs(4) = 14 bytes
   // But according to the output we have 12O, so we need to handle this differently
   if (grp->Obytes >= 12 && grp->Ibytes >= 18 && fieldbus->slave_count >= 1) {
      // Access the first slave's process data directly using byte offsets
      // This accounts for the actual mapping on the L7NH drive
      
      // For now, use the actual byte counts we have:
      uint16 *controlword = (uint16*)(grp->outputs);
      int32 *target_torque = (int32*)(grp->outputs + 2);    // After 2-byte controlword

      // Maintain the operational state (control word = 15)
      *controlword = CW_ENABLE_OPERATION;
      
      // Set target torque to user-specified value
      *target_torque = fieldbus->user_target_torque;
      
      // For digital outputs, we'll need to access them if they exist
      // Based on our mapping: controlword(2) + target_torque(4) = 6 bytes
      // We have 12 bytes total, so more bytes for digital outputs (or padding)
      if (grp->Obytes >= 12) {
          uint32 *digital_outputs = (uint32*)(grp->outputs + 6);  // After 2+4 bytes
          
          // Set digital outputs based on elapsed time (as in Python script)
          time_t current_time = time(NULL);
          double elapsed_time = difftime(current_time, fieldbus->start_time);
          
          if (elapsed_time < 5.0) {
              // Set digital output to 0x10000 (65536) for first 5 seconds
              *digital_outputs = 65536;  // 0x10000
              
              // Also write to object 0x60FE subindex 1 as in Python script
              uint32 dig_out_1 = 0x10000;
              ecx_contextt *ctx = &fieldbus->context;
              ecx_SDOwrite(ctx, 1, 0x60FE, 1, FALSE, sizeof(dig_out_1), &dig_out_1, EC_TIMEOUTRXM);
          } else {
              // Set digital output to 0x20000 (131072) after 5 seconds
              *digital_outputs = 131072;  // 0x20000
              
              // Also write to object 0x60FE subindex 1 as in Python script
              uint32 dig_out_2 = 0x20000;
              ecx_contextt *ctx = &fieldbus->context;
              ecx_SDOwrite(ctx, 1, 0x60FE, 1, FALSE, sizeof(dig_out_2), &dig_out_2, EC_TIMEOUTRXM);
          }
      }
      
      // Access input data similarly - we have 20I bytes
      // Input structure is expected to be: statusword(2) + velocity_actual(4) + torque_actual(2) + ...
      uint16 *statusword = (uint16*)(grp->inputs);
      int32 *velocity_actual_value = (int32*)(grp->inputs + 2);  // After 2-byte statusword
      int16 *torque_actual_value = (int16*)(grp->inputs + 6);   // After 2+4 bytes
      
      // Calculate RPM from velocity actual value based on 524288 encoder resolution
      // From the user observation, when actual motor speed is around 5000 RPM,
      // the displayed value is around 84000.
      // The difference factor is about: 84000 / 5000 = 16.8
      // So: actual RPM = velocity_actual_value / 520.2  (corrected calculation based on user observation)
      double actual_rpm = (*velocity_actual_value / 520.2);  // Corrected calculation based on user observation
      
      // Store the actual RPM for GUI display
      fieldbus->actual_rpm = actual_rpm;
      
      // Update the GUI with real-time RPM display
      draw_gui(actual_rpm, fieldbus->user_target_torque, *torque_actual_value);
      
      // Only occasionally print to console to avoid interfering with GUI display
      static int print_counter = 0;
      if (print_counter++ % 10 == 0) {  // Print every 10th iteration
          printf("\nRPM_TARGET: %.1f, RPM_ACTUAL: %.1f, TQ_ACTUAL: %d\n", 
                 fieldbus->user_target_torque / 10.0, actual_rpm, *torque_actual_value);
      }
      
      // Flush the output to make sure it's visible immediately
      fflush(stdout);
   } else {
      // Show debug info if the condition fails
      printf("DEBUG: grp->Obytes=%d (need 12), grp->Ibytes=%d (need 18), slave_count=%d\n",
             grp->Obytes, grp->Ibytes, fieldbus->slave_count);
      fflush(stdout);
   }
   
   return TRUE;
}

static void
fieldbus_check_state(Fieldbus *fieldbus)
{
   ecx_contextt *context;
   ec_groupt *grp;
   ec_slavet *slave;
   int i;

   context = &fieldbus->context;
   grp = context->grouplist + fieldbus->group;
   grp->docheckstate = FALSE;
   ecx_readstate(context);
   for (i = 1; i <= context->slavecount; ++i)
   {
      slave = context->slavelist + i;
      if (slave->group != fieldbus->group)
      {
         /* This slave is part of another group: do nothing */
      }
      else if (slave->state != EC_STATE_OPERATIONAL)
      {
         grp->docheckstate = TRUE;
         if (slave->state == EC_STATE_SAFE_OP + EC_STATE_ERROR)
         {
            printf("* Slave %d is in SAFE_OP+ERROR, attempting ACK\n", i);
            slave->state = EC_STATE_SAFE_OP + EC_STATE_ACK;
            ecx_writestate(context, i);
         }
         else if (slave->state == EC_STATE_SAFE_OP)
         {
            printf("* Slave %d is in SAFE_OP, change to OPERATIONAL\n", i);
            slave->state = EC_STATE_OPERATIONAL;
            ecx_writestate(context, i);
         }
         else if (slave->state > EC_STATE_NONE)
         {
            if (ecx_reconfig_slave(context, i, EC_TIMEOUTRET))
            {
               slave->islost = FALSE;
               printf("* Slave %d reconfigured\n", i);
            }
         }
         else if (!slave->islost)
         {
            ecx_statecheck(context, i, EC_STATE_OPERATIONAL, EC_TIMEOUTRET);
            if (slave->state == EC_STATE_NONE)
            {
               slave->islost = TRUE;
               printf("* Slave %d lost\n", i);
            }
         }
      }
      else if (slave->islost)
      {
         if (slave->state != EC_STATE_NONE)
         {
            slave->islost = FALSE;
            printf("* Slave %d found\n", i);
         }
         else if (ecx_recover_slave(context, i, EC_TIMEOUTRET))
         {
            slave->islost = FALSE;
            printf("* Slave %d recovered\n", i);
         }
      }
   }

   if (!grp->docheckstate)
   {
      printf("All slaves resumed OPERATIONAL\n");
   }
}

int main(int argc, char *argv[])
{
   Fieldbus fieldbus;

   if (argc != 2)
   {
      ec_adaptert *adapter = NULL;
      ec_adaptert *head = NULL;
      printf("Usage: simple_7 IFNAME1\n"
             "IFNAME1 is the NIC interface name, e.g. 'eth0'\n");

      printf("\nAvailable adapters:\n");
      head = adapter = ec_find_adapters();
      while (adapter != NULL)
      {
         printf("    - %s  (%s)\n", adapter->name, adapter->desc);
         adapter = adapter->next;
      }
      ec_free_adapters(head);
      return 1;
   }

   // Prompt user for target torque value
   printf("Enter target torque value in percentage (-100.0 to +100.0): ");
   double user_input;
   if (scanf("%lf", &user_input) != 1) {
      printf("Invalid input. Using default value of 50.0.\n");
      user_input = 50.0;
   }
   
   // Clamp the input to the valid range
   if (user_input < -100.0) {
       user_input = -100.0;
       printf("Clamped to minimum value: -100.0\n");
   } else if (user_input > 100.0) {
       user_input = 100.0;
       printf("Clamped to maximum value: 100.0\n");
   }
   
   // Convert percentage to appropriate torque units
   int32 target_torque_units = (int32)(user_input * 10.0);  // Scale by 10 (50% = 500 units)
   
   fieldbus_initialize(&fieldbus, argv[1]);
   fieldbus.user_target_torque = target_torque_units;  // Set the calculated torque value
   
   if (fieldbus_start(&fieldbus))
   {
      int i;
      printf("Starting cyclic synchronous torque control with target torque: %.1f%% (%d units) - Real-time GUI will display RPM\n", 
             user_input, target_torque_units);
      
      // Initial draw of the GUI
      draw_gui(0.0, target_torque_units, 0.0);
      
      for (i = 1; i <= 1000; ++i)   /* Run for 1000 iterations (about 10+ seconds with 10ms sleep) */
      {
         if (!fieldbus_dump(&fieldbus))
         {
            fieldbus_check_state(&fieldbus);
         }
         osal_usleep(10000);  /* 10ms, matching Python script */
      }
      printf("\nCyclic synchronous torque control test completed.\n");
      fieldbus_stop(&fieldbus);
   } else {
      printf("Failed to start fieldbus communication.\n");
   }

   return 0;
}