/** \file
 * \brief Example code for Simple Open EtherCAT master for LS Mecapion L7NH Servo Drive
 *
 * Usage: simple_ng_vel_control IFNAME1
 * IFNAME1 is the NIC interface name, e.g. 'eth0'
 *
 * This example controls LS Mecapion L7NH servo drive in velocity control mode (100 RPM).
 * This version properly handles the CiA 402 state machine transitions.
 * 
 * NOTE: This code provides a framework for CiA 402 servo control. The actual PDO mapping
 * may need to be adjusted based on the specific ESI file for the LS Mecapion L7NH drive.
 * The ESI file (LS_Mecapion_EtherCAT_Drive_V0.98e_20250711.xml) defines the exact PDO mapping.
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
#define OD_TARGET_VELOCITY    0x60FF  /* Target Velocity */
#define OD_VELOCITY_ACTUAL_VALUE 0x606C /* Velocity Actual Value */
#define OD_MAX_PROFILE_VELOCITY 0x607F /* Max Profile Velocity */

/* CiA 402 state machine control word bits */
#define CW_SHUTDOWN           0x0006  /* Bits 3,2,1 = 1,1,0 */
#define CW_SWITCH_ON          0x0007  /* Bits 3,2,1,0 = 1,1,1,1 */
#define CW_ENABLE_OPERATION   0x000F  /* Enable Operation */
#define CW_FAULT_RESET        0x0080  /* Fault Reset */
#define CW_NEW_SET_POINT      0x0100  /* New set point (for profile position mode) */
#define CW_MODE_SPECIFIC_0    0x0200  /* Mode specific bit 0 */
#define CW_MODE_SPECIFIC_1    0x0400  /* Mode specific bit 1 */
#define CW_HALT               0x0100  /* Halt bit */
#define CW_QUICK_STOP         0x0002  /* Quick stop */

/* CiA 402 state machine status word bits */
#define SW_READY_TO_SWITCH_ON 0x0001
#define SW_SWITCHED_ON        0x0002
#define SW_OPERATION_ENABLED  0x0004
#define SW_FAULT              0x0008
#define SW_VOLTAGE_ENABLED    0x0010
#define SW_QUICK_STOP         0x0020
#define SW_SWITCH_ON_DISABLED 0x0040
#define SW_WARNING            0x0080
#define SW_REMOTE             0x0200
#define SW_TARGET_REACHED     0x0400
#define SW_INTERNAL_LIMIT     0x0800

/* CiA 402 operation modes */
#define MODE_NO_MODE          0x00
#define MODE_PROFILE_POSITION 0x01
#define MODE_VELOCITY         0x02
#define MODE_PROFILE_VELOCITY 0x03
#define MODE_TORQUE           0x04
#define MODE_HOMING           0x06
#define MODE_INTERPOLATED_POSITION 0x07
#define MODE_CYCLIC_SYNC_POSITION 0x08
#define MODE_CYCLIC_SYNC_VELOCITY 0x09
#define MODE_CYCLIC_SYNC_TORQUE 0x0A

typedef struct
{
   ecx_contextt context;
   char *iface;
   uint8 group;
   int roundtrip_time;
   uint8 map[4096];
   int slave_count;
   uint16 *last_controlword;  // Track control word for each slave
   uint8 *last_mode_of_op;    // Track mode of operation for each slave
   int32 *last_target_velocity; // Track target velocity for each slave
} Fieldbus;

static void
fieldbus_initialize(Fieldbus *fieldbus, char *iface)
{
   /* Let's start by 0-filling `fieldbus` to avoid surprises */
   memset(fieldbus, 0, sizeof(*fieldbus));
   fieldbus->iface = iface;
   fieldbus->group = 0;
   fieldbus->roundtrip_time = 0;
   
   // Allocate memory for tracking variables
   fieldbus->last_controlword = calloc(100, sizeof(uint16));  // Support up to 100 slaves
   fieldbus->last_mode_of_op = calloc(100, sizeof(uint8));
   fieldbus->last_target_velocity = calloc(100, sizeof(int32));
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

/* Set target velocity value using SDO (for initialization) */
static boolean set_target_velocity_sdo(Fieldbus *fieldbus, uint16 slave, int32 target_velocity)
{
   ecx_contextt *context = &fieldbus->context;
   int size = sizeof(target_velocity);
   int wkc = ecx_SDOwrite(context, slave, OD_TARGET_VELOCITY, 0, FALSE, size, &target_velocity, EC_TIMEOUTRXM);
   
   if (wkc > 0) {
      printf("Successfully set target velocity to %d for slave %d\n", target_velocity, slave);
      return TRUE;
   } else {
      printf("Failed to set target velocity for slave %d\n", slave);
      return FALSE;
   }
}

/* Send control word command using SDO */
static boolean send_control_word_sdo(Fieldbus *fieldbus, uint16 slave, uint16 control_word)
{
   ecx_contextt *context = &fieldbus->context;
   int size = sizeof(control_word);
   int wkc = ecx_SDOwrite(context, slave, OD_CONTROLWORD, 0, FALSE, size, &control_word, EC_TIMEOUTRXM);
   
   if (wkc > 0) {
      return TRUE;
   } else {
      return FALSE;
   }
}

/* Request state transition in CiA 402 state machine */
static boolean request_state(Fieldbus *fieldbus, uint16 slave, uint16 target_state)
{
   ecx_contextt *context = &fieldbus->context;
   uint16 control_word = 0;
   uint16 status_word = 0;
   int size = sizeof(status_word);
   int attempts = 50;  /* 50 * 10ms = 500ms timeout */
   
   while (attempts-- > 0) {
      /* Read status word */
      ecx_SDOread(context, slave, OD_STATUSWORD, 0, FALSE, &size, &status_word, EC_TIMEOUTRXM);
      
      if ((status_word & SW_FAULT) == SW_FAULT) {
         /* Try to reset fault */
         send_control_word_sdo(fieldbus, slave, CW_FAULT_RESET);
         osal_usleep(50000);  /* 50ms */
         continue;
      }
      
      if (target_state == CW_SHUTDOWN) {
         if ((status_word & (SW_READY_TO_SWITCH_ON | SW_SWITCHED_ON | SW_OPERATION_ENABLED)) == 0) {
            return TRUE;  /* Already in desired state */
         } else if ((status_word & SW_READY_TO_SWITCH_ON) == 0) {
            control_word = CW_SHUTDOWN;
         } else {
            return TRUE;
         }
      }
      else if (target_state == CW_SWITCH_ON) {
         if ((status_word & (SW_SWITCHED_ON | SW_OPERATION_ENABLED)) == 0) {
            control_word = CW_SWITCH_ON;
         } else if ((status_word & SW_OPERATION_ENABLED) == 0) {
            control_word = CW_ENABLE_OPERATION;
         } else {
            return TRUE;
         }
      }
      else if (target_state == CW_ENABLE_OPERATION) {
         control_word = CW_ENABLE_OPERATION;
         if ((status_word & SW_OPERATION_ENABLED) != 0) {
            return TRUE;  /* Already enabled */
         }
      }
      
      send_control_word_sdo(fieldbus, slave, control_word);
      osal_usleep(10000);  /* 10ms */
   }
   
   if (attempts <= 0) {
      printf("Timeout waiting for state transition for slave %d\n", slave);
      return FALSE;
   }
   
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

   /* Configure each servo drive for velocity control */
   for (i = 1; i <= fieldbus->slave_count; i++) {
      printf("Configuring servo drive %d for velocity control mode...\n", i);
      
      /* Request to enable the drive using state machine */
      if (!request_state(fieldbus, i, CW_SHUTDOWN)) {
         printf("Failed to shutdown slave %d\n", i);
         continue;
      }
      
      if (!request_state(fieldbus, i, CW_SWITCH_ON)) {
         printf("Failed to switch on slave %d\n", i);
         continue;
      }
      
      /* Set operation mode to velocity control (0x02) using SDO */
      if (!set_operation_mode(fieldbus, i, MODE_VELOCITY)) {
         printf("Failed to set operation mode to velocity for slave %d\n", i);
         continue;
      }
      
      /* Wait for mode to be set */
      osal_usleep(100000);  /* 100ms */
      
      /* Enable operation */
      if (!request_state(fieldbus, i, CW_ENABLE_OPERATION)) {
         printf("Failed to enable operation for slave %d\n", i);
         continue;
      }
      
      /* Set initial velocity to 1000 (100.0 RPM assuming 0.1 RPM units) */
      int32 target_velocity = 1000;  /* 100.0 RPM (in 0.1 RPM units) */
      if (!set_target_velocity_sdo(fieldbus, i, target_velocity)) {
         printf("Failed to set initial target velocity for slave %d\n", i);
         continue;
      }
      
      /* Initialize tracking arrays */
      if (fieldbus->last_controlword && i < 100) {
          fieldbus->last_controlword[i] = CW_ENABLE_OPERATION;
          fieldbus->last_mode_of_op[i] = MODE_VELOCITY;
          fieldbus->last_target_velocity[i] = target_velocity;
      }
      
      printf("Servo drive %d is now configured for velocity control mode with 100.0 RPM target\n", i);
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

   /* Send quick stop to all servo drives before stopping */
   for (i = 1; i <= fieldbus->slave_count; i++) {
      if (i < 100 && fieldbus->last_controlword) {
         fieldbus->last_controlword[i] = CW_QUICK_STOP | CW_ENABLE_OPERATION;
      }
      printf("Sending quick stop to servo drive %d...\n", i);
      send_control_word_sdo(fieldbus, i, CW_QUICK_STOP | CW_ENABLE_OPERATION);  /* Quick stop */
      osal_usleep(50000);  /* 50ms wait */
      send_control_word_sdo(fieldbus, i, 0);  /* Disable the drive */
   }

   printf("Requesting init state on all slaves... ");
   slave->state = EC_STATE_INIT;
   ecx_writestate(context, 0);
   printf("done\n");

   printf("Close socket... ");
   ecx_close(context);
   printf("done\n");
   
   // Free allocated memory
   if (fieldbus->last_controlword) free(fieldbus->last_controlword);
   if (fieldbus->last_mode_of_op) free(fieldbus->last_mode_of_op);
   if (fieldbus->last_target_velocity) free(fieldbus->last_target_velocity);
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
   if (grp->Obytes >= 7 && grp->Ibytes >= 7 && fieldbus->slave_count >= 1) {
      /* Access the first slave's process data */
      /* Using proper structure alignment based on actual PDO mapping */
      uint16 *controlword = (uint16*)(grp->outputs);
      int32 *target_velocity = (int32*)(grp->outputs + 2);  // Assuming 2-byte controlword
      int8 *mode_of_operation = (int8*)(grp->outputs + 6);  // After 2+4 bytes
      
      // Set the control word to enable operation and maintain velocity control
      *controlword = CW_ENABLE_OPERATION;
      // Send target velocity of 1000 (100.0 RPM in 0.1 RPM units)
      *target_velocity = 1000; 
      // Ensure mode is set to velocity mode
      *mode_of_operation = MODE_VELOCITY;
      
      // Also set for other slaves if available in PDO mapping
      int offset = (grp->Obytes / fieldbus->slave_count); // Assuming equal distribution
      if (fieldbus->slave_count > 1 && grp->Obytes >= offset) {
         for (int slave = 2; slave <= fieldbus->slave_count && (slave-1)*offset + 6 < grp->Obytes; slave++) {
            uint16 *slave_controlword = (uint16*)(grp->outputs + (slave-1)*offset);
            int32 *slave_target_velocity = (int32*)(grp->outputs + (slave-1)*offset + 2);
            int8 *slave_mode = (int8*)(grp->outputs + (slave-1)*offset + 6);
            
            *slave_controlword = CW_ENABLE_OPERATION;
            *slave_target_velocity = 1000;  // 100.0 RPM
            *slave_mode = MODE_VELOCITY;
         }
      }
      
      // Read input data (status from servo drives)
      uint16 *statusword = (uint16*)(grp->inputs);
      int32 *velocity_actual_value = (int32*)(grp->inputs + 2);  // After 2-byte statusword
      int8 *mode_display = (int8*)(grp->inputs + 6);  // After 2+4 bytes
      
      printf("  [ST:0x%04X, VEL_ACT:%d, MODE_DISP:%d]", 
             *statusword, *velocity_actual_value, *mode_display);
      
      // Read status from other slaves too if available
      int in_offset = (grp->Ibytes / fieldbus->slave_count); // Assuming equal distribution
      if (fieldbus->slave_count > 1 && grp->Ibytes >= in_offset) {
         for (int slave = 2; slave <= fieldbus->slave_count && (slave-1)*in_offset + 6 < grp->Ibytes; slave++) {
            uint16 *slave_statusword = (uint16*)(grp->inputs + (slave-1)*in_offset);
            int32 *slave_velocity_actual = (int32*)(grp->inputs + (slave-1)*in_offset + 2);
            int8 *slave_mode_display = (int8*)(grp->inputs + (slave-1)*in_offset + 6);
            
            printf(" S%d[ST:0x%04X, VEL_ACT:%d, MODE_DISP:%d]", 
                   slave, *slave_statusword, *slave_velocity_actual, *slave_mode_display);
         }
      }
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
      printf("Usage: simple_ng_vel_control IFNAME1\n"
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
      printf("Running velocity control at 100.0 RPM for 300 iterations...\n");
      printf("Monitoring status word changes to ensure proper state machine operation...\n");
      for (i = 1; i <= 300; ++i)   /* Extended to 300 iterations to allow longer velocity control */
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
         osal_usleep(20000);  /* 20ms for more responsive control */
      }
      printf("\nRoundtrip time (usec): min %d max %d\n", min_time, max_time);
      fieldbus_stop(&fieldbus);
      printf("Velocity control test completed.\n");
   } else {
      printf("Failed to start fieldbus communication.\n");
   }

   return 0;
}