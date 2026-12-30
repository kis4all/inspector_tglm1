/** \file
 * \brief Example code for Simple Open EtherCAT master for LS Mecapion L7NH Servo Drive
 *
 * Usage: simple_ng_torque IFNAME1
 * IFNAME1 is the NIC interface name, e.g. 'eth0'
 *
 * This example properly controls LS Mecapion L7NH servo drive in torque control mode.
 * Based on the working Python implementation, this version properly handles the 
 * state machine transitions and PDO mappings.
 * 
 * NOTE: This code follows the same control sequence as the working Python script:
 * 1. Sets operation mode to torque control (4)
 * 2. Executes state transitions 6 -> 7 -> 15 in sequence
 * 3. Continuously sends target torque via PDO
 */

#include "soem/soem.h"
#include "soem/ec_type.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* CiA 402 standard object dictionary entries for servo drives */
#define OD_CONTROLWORD        0x6040  /* Control Word */
#define OD_STATUSWORD         0x6041  /* Status Word */
#define OD_MODES_OF_OPERATION 0x6060  /* Modes of Operation */
#define OD_MODES_OF_OPERATION_DISP 0x6061  /* Modes of Operation Display */
#define OD_TARGET_TORQUE      0x6071  /* Target Torque */
#define OD_MAX_TORQUE         0x6072  /* Max Torque */
#define OD_TORQUE_ACTUAL_VALUE 0x6077 /* Torque Actual Value */
#define OD_VELOCITY_ACTUAL_VALUE 0x606C /* Velocity Actual Value */

/* PDO mapping addresses used in the Python script */
#define SM_OUTPUT_ADDR        0x1601  /* Output mapping */
#define SM_INPUT_ADDR         0x1A01  /* Input mapping */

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
#define MODE_CYCLIC_SYNC_TORQUE 0x0A

/* Structure matching Python InputPdo */
typedef struct {
    uint16 statusword;
    int32 velocity_actual_value;
    int16 torque_actual_value;
    uint16 touch_probe_status;
    int32 touch_probe_1_positive_edge_position_value;
    uint32 digital_inputs;
} InputPdo;

/* Structure matching Python OutputPdo */
typedef struct {
    int16 controlword;
    int32 target_velocity;
    int16 target_torque;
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
} Fieldbus;

static void
fieldbus_initialize(Fieldbus *fieldbus, char *iface)
{
   /* Let's start by 0-filling `fieldbus` to avoid surprises */
   memset(fieldbus, 0, sizeof(*fieldbus));

   fieldbus->iface = iface;
   fieldbus->group = 0;
   fieldbus->roundtrip_time = 0;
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

/* Configure PDO mapping based on Python script */
static boolean configure_pdo_mapping(Fieldbus *fieldbus, uint16 slave)
{
   ecx_contextt *context = &fieldbus->context;
   
   // Configure output mapping (TxPDO) - based on Python script
   // 0x60FF0020 - Target Velocity, 32-bit
   // 0x60710010 - Target Torque, 16-bit
   uint32 output_mapping[] = {
       0x60FF0020,  // Target Velocity (32-bit) - index 0x60FF, subindex 0, 32 bits
       0x60710010   // Target Torque (16-bit) - index 0x6071, subindex 0, 16 bits
   };
   
   // Configure input mapping (RxPDO) - based on Python script
   // 0x606C0020 - Velocity Actual Value, 32-bit
   // 0x60770010 - Torque Actual Value, 16-bit
   uint32 input_mapping[] = {
       0x606C0020,  // Velocity Actual Value (32-bit)
       0x60770010   // Torque Actual Value (16-bit)
   };
   
   // Write output mapping
   int size = sizeof(output_mapping);
   int wkc = ecx_SDOwrite(context, slave, 0x1601, 0, FALSE, size, output_mapping, EC_TIMEOUTRXM);
   if (wkc <= 0) {
       printf("Failed to configure output PDO mapping for slave %d\n", slave);
       return FALSE;
   }
   
   // Write input mapping
   size = sizeof(input_mapping);
   wkc = ecx_SDOwrite(context, slave, 0x1A01, 0, FALSE, size, input_mapping, EC_TIMEOUTRXM);
   if (wkc <= 0) {
       printf("Failed to configure input PDO mapping for slave %d\n", slave);
       return FALSE;
   }
   
   printf("Successfully configured PDO mapping for slave %d\n", slave);
   return TRUE;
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
   printf("done\n");

   printf("Send a roundtrip to make outputs in slaves happy... ");
   fieldbus_roundtrip(fieldbus);
   printf("done\n");

   /* Configure each servo drive for torque control */
   for (i = 1; i <= fieldbus->slave_count; i++) {
      printf("Configuring servo drive %d for torque control mode...\n", i);
      
      // Configure PDO mapping first
      configure_pdo_mapping(fieldbus, i);
      
      /* Set operation mode to profile torque control (0x04) using SDO */
      if (!set_operation_mode(fieldbus, i, MODE_PROFILE_TORQUE)) {
         printf("Failed to set operation mode to torque for slave %d\n", i);
         continue;
      }
      
      /* Wait for mode to be set */
      osal_usleep(100000);  /* 100ms */
      
      printf("Servo drive %d is now configured for torque control mode\n", i);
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
         return TRUE;
      }
   }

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

static void
fieldbus_stop(Fieldbus *fieldbus)
{
   ecx_contextt *context;
   ec_slavet *slave;
   int i;

   context = &fieldbus->context;
   /* Act on slave 0 (a virtual slave used for broadcasting) */
   slave = context->slavelist;

   /* Send disable command to all servo drives before stopping */
   for (i = 1; i <= fieldbus->slave_count; i++) {
      printf("Disabling servo drive %d...\n", i);
      // Send 0 to control word to disable
      ecx_SDOwrite(context, i, OD_CONTROLWORD, 0, FALSE, sizeof(uint16), &(uint16){0}, EC_TIMEOUTRXM);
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
   uint32 n;
   int wkc, expected_wkc;

   context = &fieldbus->context;
   grp = context->grouplist + fieldbus->group;

   wkc = fieldbus_roundtrip(fieldbus);
   expected_wkc = grp->outputsWKC * 2 + grp->inputsWKC;
   printf("%6d usec  WKC %d", fieldbus->roundtrip_time, wkc);
   if (wkc < expected_wkc)
   {
      printf(" wrong (expected %d)\n", expected_wkc);
      return FALSE;
   }

   printf("  O:");
   for (n = 0; n < grp->Obytes; ++n)
   {
      printf(" %02X", grp->outputs[n]);
   }
   printf("  I:");
   for (n = 0; n < grp->Ibytes; ++n)
   {
      printf(" %02X", grp->inputs[n]);
   }
   printf("  T: %lld", (long long)context->DCtime);
   
   /* Access mapped process data for real-time control */
   if (grp->Obytes >= sizeof(OutputPdo) && grp->Ibytes >= sizeof(InputPdo) && fieldbus->slave_count >= 1) {
      /* Access the first slave's process data using structures that match the Python implementation */
      
      OutputPdo *output = (OutputPdo*)(grp->outputs);
      
      // Execute state machine transitions in sequence: 6 -> 7 -> 15
      // The Python script shows the sequence [6, 7, 15] being sent in order
      static int state_step = 0;
      static int step_counter = 0;
      
      // First, perform the state machine transitions (just once at startup)
      if (state_step < 3) {
         uint16 control_seq[] = {6, 7, 15};
         output->controlword = control_seq[state_step];
         
         if (step_counter < 20) {  // Hold each state for about 20 cycles (400ms with 20ms delay)
            step_counter++;
         } else {
            step_counter = 0;
            state_step++;
         }
      } else {
         // After initialization, maintain the operational state
         output->controlword = 15;  // Enable Operation
      }
      
      // Set target torque to 20% (value of 200 if max is 1000, or adjust as needed)
      output->target_torque = 200;  // 20% torque - adjust based on your drive's specification
      
      // Set target velocity to 0 in torque mode (not used but may be needed)
      output->target_velocity = 0;
      
      // Set digital outputs if needed (0x20000 is used in the Python script)
      output->digital_outputs = 0x20000;  // Ready signal
      
      // Read input data (status from servo drives)
      InputPdo *input = (InputPdo*)(grp->inputs);
      
      // Calculate RPM from velocity actual value (Python divides by 262144 and multiplies by 60)
      int actual_rpm = (int)(input->velocity_actual_value / 262144.0 * 60);
      
      printf("  [ST:0x%04X, VEL_ACT:%d(%dRPM), TORQUE_ACT:%d, DIG_IN:0x%08X]", 
             input->statusword, input->velocity_actual_value, actual_rpm, 
             input->torque_actual_value, input->digital_inputs);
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
      printf("Usage: simple_ng_torque IFNAME1\n"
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

   fieldbus_initialize(&fieldbus, argv[1]);
   if (fieldbus_start(&fieldbus))
   {
      int i, min_time, max_time;
      min_time = max_time = 0;
      printf("Running torque control with proper state sequence (6->7->15) and 20%% torque...\n");
      for (i = 1; i <= 200; ++i)   /* Run for 200 iterations */
      {
         printf("Iteration %4d:", i);
         if (!fieldbus_dump(&fieldbus))
         {
            fieldbus_check_state(&fieldbus);
         }
         else if (i == 1)
         {
            min_time = max_time = fieldbus.roundtrip_time;
         }
         else if (fieldbus.roundtrip_time < min_time)
         {
            min_time = fieldbus.roundtrip_time;
         }
         else if (fieldbus.roundtrip_time > max_time)
         {
            max_time = fieldbus.roundtrip_time;
         }
         osal_usleep(20000);  /* 20ms */
      }
      printf("\nRoundtrip time (usec): min %d max %d\n", min_time, max_time);
      fieldbus_stop(&fieldbus);
      printf("Torque control test completed.\n");
   } else {
      printf("Failed to start fieldbus communication.\n");
   }

   return 0;
}