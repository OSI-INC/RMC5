-- RISC Microcontroller, Five-Bit Opcodes (RMC5) 
--
-- Copyright (C) 2026 Kevan Hashemi, Open Source Instruments Inc.
--
-- This program is free software; you can redistribute it and/or
-- modify it under the terms of the GNU General Public License
-- as published by the Free Software Foundation; either version 2
-- of the License, or (at your option) any later version.
--
-- This program is distributed in the hope that it will be useful,
-- but WITHOUT ANY WARRANTY; without even the implied warranty of
-- MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
-- GNU General Public License for more details.
--
-- You should have received a copy of the GNU General Public License
-- along with this program; if not, write to the Free Software
-- Foundation, Inc., 59 Temple Place - Suite 330, Boston, MA 02111-1307, 
-- USA.

-- The RMC5 requires separate instruction and process memories. Both 
-- memories have maximum size set by addr_len. The instruction memory 
-- locations contain five-bit opcodes in the top bits and addr_len 
-- operands in the bottom bits. The operand can be an address in 
-- instruction memory, an address in process memory, or it can be 
-- ignored. The operand is never a constant data value: we obtain 
-- constants by reading them from process memory locations. Process 
-- memory locations are always eight bits wide.

-- The RMC5 clock, CK, can be any speed up to a maximum dictated by
-- the logic chip setup, hold, and propagation times, which is about
-- 10 MHz in an LCMXO2-ZE chip running with supply voltage 1.14 V.

-- The program stack is internal to this entity, implemented in
-- distributed RAM. The length of the stack is set by the sp_len generic
-- constant. The width of each stack entry is the greater of the data 
-- width, which is always eight, and the address length, which can be 
-- five to sixteen. The stack provides asynchronous reads and synchronous 
-- writes.

-- The instruction memory and process memory are external to the RMC5.-- The instruction memory should be pre-loaded with the program. It 
-- can be asynchronous or synchronous, but if it is synchronous, the
-- instruction memory must be read on the falling edge of CK and written 
-- on the rising edge of CK. Writing to instruction memory implies a 
-- dual-port memory to which we can write one location even as we are 
-- reading from another location. We avoid conflict within the dual-port 
-- memory by writing and reading on different edges of CK. We can use 
-- Embedded Block RAM (EBR) for instruction memory, configured as ROM or 
-- DPRAM. All EBR memory is synchronous. We can also use asynchronous, 
-- distributed ROM.

-- The process memory must be asynchronous on read cycles whenever the
-- instruction memory is synchronous. If we equip the RMC5 with an 
-- asynchronous instruction memory, then we can use a process memory
-- that is synchronous on read cycles, but this is unlikely to be the
-- case because we tend to want a large instruction memory, which will
-- reside in EBR, and therefore be synchronous. So in practice, our 
-- process memory must be asynchronous, or pseudo-asynchronous by being
-- clocked on an edge between the falling edge of CK and the rising
-- edge. Otherwise, it is impossible for the processor to complete a 
-- read instruction in one clock cycle. The Read Data Strobe (RDS) 
-- indicates that the processor will consume mcu_data_in on the next 
-- rising edge of CK. Peripherals may respond to the read on that same 
-- edge, as might a FIFO buffer. Process memory writes take place on 
-- the rising edge of CK when Write Data Strobe (WDS) is asserted. The 
-- address and outgoing data are provided by mcu_addr and mcu_data_out. 
-- Consecutive read or write instructions may leave RDS or WDS asserted 
-- continuously.

-- The RMC5 instructions do not carry data constants. Data constants 
-- must be provided by locations in process memory. Either the process
-- memory must contain eight-bit ROM containing the constants, or the
-- process RAM must be initialized with constants in certain locations,
-- or a 256-byte range of memory can return the lower eight bits of
-- the address as a constant.

-- The IRQ input is the interrupt request line from external logic. 
-- The memory management unit (MMU) must provide a way for the MCU to 
-- clear the IRQ signal so it can get back to its main program. The ISRV 
-- output is a flag to show that an interrupt is being serviced. The flag 
-- is set on the falling edge of the clock, which is convenient for the 
-- clock boost state machines we tend to use in our battery-powered 
-- devices. Interrupt entry saves the program counter on the stack and 
-- sets the Interrupt Disable flag. The accumulator, index register, and 
-- arithmetic flags are not saved automatically. The interrupt routine 
-- must preserve these if required. Nested interrupts are not supported 
-- by the ISRV mechanism. The RESET signal will put the program counter 
-- back to start_pc. Interrupts execute from interrupt_pc.

-- V1.1, [29-OCT-26] Combinatorial instruction memory interface,
-- combinatorial read interface with external process memory.
-- The WDS signal indicates that the microcontroller will write
-- to process memory on the next rising edge of CK. The address
-- and data must be valid at that edge. Consecutive write
-- instructions may leave WDS asserted continuously.

-- V1.2, [26-NOV-26] Change control ports to boolean. Add CKEN to
-- permit suspension of instruction execution. Inhibit process memory
-- accesses and stack writes during RESET or suspension. Add Read
-- Data Strobe (RDS), increasing size from 233 LUTs to 247 LUTs
-- when used. When RDS is unused, size remains 233 LUTs.

-- V1.3, [29-NOV-26] Remove nop and ld_IX_nn instructions. Replace
-- with push_IX and pop_IX. The IX register is now at most an eight-
-- bit address, and we combine it with ones in upper address bits
-- to create a process address in the upper 256 bytes of process
-- memory. We can now load IX into A and perform manipulations,
-- then load it back. We can store pointers in memory that we can
-- use to access what we will call the Process RAM. Size increases
-- to 251 LUTs.

library ieee;  
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity RMC5_MCU is 
	generic (
		addr_len : positive := 10; -- Range 4-16 for 32 to 65536 locations
		data_len : positive := 8; -- Must be 8 for 8-bit data
		opcode_len : positive := 5; -- Must be 5 for 32 opcodes
		operand_len : positive := addr_len; -- All operands are memory addresses
		instr_len : positive := opcode_len+addr_len; -- Instruction memory width
		sp_len : positive := 4; -- 2-16 for 4 to 65536 stack entries
		start_pc : natural := 0; -- A location in instruction memory
		interrupt_pc : natural := 1 -- A location in instruction memory
	);
	port (
		prog_cntr : out std_logic_vector(addr_len-1 downto 0); -- Outgoing Program Counter
		prog_data : in std_logic_vector(instr_len-1 downto 0); -- Incoming Program Data
		mcu_data_out : out std_logic_vector(data_len-1 downto 0); -- Outgoing Data Bus
		mcu_data_in : in std_logic_vector(data_len-1 downto 0); -- Incoming Data Bus
		mcu_addr : out std_logic_vector(addr_len-1 downto 0); -- Outgoing Address Bus
		WDS : out boolean; -- Write Data Strobe
		RDS : out boolean; -- Read Data Strobe
		IRQ : in boolean; -- Interrupt Request
		ISRV : out boolean; -- Interrupt Service
		RESET : in std_logic; -- Hard Reset
		CK : in std_logic; -- The clock, duty cycle 50%, CPU uses rising edges
		CKEN : in boolean -- Clock Enable, enable instruction execution and writes
	); 
end;

architecture behavior of RMC5_MCU is 

-- Instruction types.
	subtype instruction_type is std_logic_vector(instr_len-1 downto 0);
	subtype opcode_type is std_logic_vector(opcode_len-1 downto 0);
	subtype operand_type is std_logic_vector(addr_len-1 downto 0);
	subtype data_type is std_logic_vector(data_len-1 downto 0);

-- Definition of operation codes. We have the constant name we will be using
-- in the VHDL definition of the CPU to refer to an operation, followed by 
-- the five-bit value by which this operation will be invoked as a 
-- program is being executed, and the instruction mnemonic that shows what
-- the instruction does, and how it is to be written in the RMC5 assembly 
-- language. We use "n" for a process memory single-location constant. We
-- use "nn" for a memory address constant. We use either "(nn)" for the
-- contents of location nn in process memory. In our constant names, we do
-- not write "(nn)" because parentheses are generally not allowed in the
-- constant names, so we write "m" instead. We write "(IX)" for the contents 
-- of location IX in process memory. We write "jp nz" for jump if not zero, 
-- "ld A,(nn)" for "load register A with the contents of process memory 
-- address nn", and so on. Our syntax for assembler code follows that of 
-- the venerable Z80 microprocessors.

-- Program control
	constant jp_nn     : opcode_type := "00000"; -- 00 jp nn
	constant call_nn   : opcode_type := "00001"; -- 01 call nn
	constant jp_nz_nn  : opcode_type := "00010"; -- 02 jp nz,nn
	constant jp_z_nn   : opcode_type := "00011"; -- 03 jp z,nn
	constant jp_nc_nn  : opcode_type := "00100"; -- 04 jp nc,nn
	constant jp_c_nn   : opcode_type := "00101"; -- 05 jp c,nn
	constant ret_cll   : opcode_type := "00110"; -- 06 ret
	constant ret_int   : opcode_type := "00111"; -- 07 rti

-- Stack and interrupt control
	constant push_A    : opcode_type := "01000"; -- 08 push A
	constant push_F    : opcode_type := "01001"; -- 09 push F
	constant push_IX   : opcode_type := "01010"; -- 0A push IX
	constant clr_iflg  : opcode_type := "01011"; -- 0B clri
	constant pop_A     : opcode_type := "01100"; -- 0C pop A
	constant pop_F     : opcode_type := "01101"; -- 0D pop F
	constant pop_IX    : opcode_type := "01110"; -- 0E pop IX
	constant set_iflg  : opcode_type := "01111"; -- 0F seti

-- Arithmetic
	constant add_A_m   : opcode_type := "10000"; -- 10 add A,(nn)
	constant adc_A_m   : opcode_type := "10001"; -- 11 adc A,(nn)
	constant sub_A_m   : opcode_type := "10010"; -- 12 sub A,(nn)
	constant sbc_A_m   : opcode_type := "10011"; -- 13 sbc A,(nn)

-- Logical and arithmetic flag control
	constant and_A_m   : opcode_type := "10100"; -- 14 and A,(nn)
	constant or_A_m    : opcode_type := "10101"; -- 15 or A,(nn)
	constant xor_A_m   : opcode_type := "10110"; -- 16 xor A,(nn)
	constant clr_aflg  : opcode_type := "10111"; -- 17 clrf

-- Direct and indexed memory access
	constant ld_A_m    : opcode_type := "11000"; -- 18 ld A,(nn)
	constant ld_A_IX   : opcode_type := "11001"; -- 19 ld A,(IX)
	constant ld_m_A    : opcode_type := "11010"; -- 1A ld (nn),A
	constant ld_IX_A   : opcode_type := "11011"; -- 1B ld (IX),A

-- Index manipulation
	constant inc_IX    : opcode_type := "11100"; -- 1C inc IX
	constant dec_IX    : opcode_type := "11101"; -- 1D dec IX

-- Rotates
	constant rl_A      : opcode_type := "11110"; -- 1E rl A
	constant rr_A      : opcode_type := "11111"; -- 1F rr A
	
-- Attributes to guide the compiler.
	attribute syn_keep : boolean;
	attribute nomerge : string;

-- Translate boolean to std_logic.
	function to_std_logic (v: boolean) return std_ulogic is
	begin if v then return('1'); else return('0'); end if; end function;

-- Obtain the maximum of two integers.
	function max_int(a, b : integer) return integer is
	begin
		if a > b then
			return a;
		else
			return b;
		end if;
	end function;
	
-- Obtain the minimum of two integers.
	function min_int(a, b : integer) return integer is
	begin
		if a < b then
			return a;
		else
			return b;
		end if;
	end function;

-- Arithmetic Logic Unit inputs.
	signal alu_in_x, alu_in_y : data_type;
	signal alu_cin : boolean;
	subtype alu_ctrl_type is unsigned(3 downto 0);
	signal alu_ctrl : alu_ctrl_type;

-- Arithmetic Logic Unit outputs. We force the compiler to keep the 
-- main alu output signal. Doing so reduces the code size.
	signal alu_out : data_type;
	signal alu_cout : boolean;
	attribute syn_keep of alu_out : signal is true;
	attribute nomerge of alu_out : signal is "";	

-- Arithmetic Logic Unit control codes.
	constant alu_cmd_add  : alu_ctrl_type := "0000"; -- Add X and Y
	constant alu_cmd_sub  : alu_ctrl_type := "0001"; -- Subtract Y from X
	constant alu_cmd_and  : alu_ctrl_type := "0100"; -- Bitwise AND of X and Y
	constant alu_cmd_xor  : alu_ctrl_type := "0101"; -- Bitwise XOR of X and Y
	constant alu_cmd_or   : alu_ctrl_type := "0110"; -- Bitwise OR of X and Y
	constant alu_cmd_rl   : alu_ctrl_type := "1000"; -- Rotate Left of X
	constant alu_cmd_rr   : alu_ctrl_type := "1100"; -- Rotate Right of X

-- Instruction fields.
	signal opcode : opcode_type;
	signal operand : operand_type;

-- The Accumulator, or Register A, in which we get the result of eight-bit 
-- arithmetic operations, logical operations, and shifts and rotations. 
-- When such an operation requires a second operand, our instruction will
-- read the second operand from process memory.
	signal reg_A : data_type;

-- The Index Register, or IX, is eighter eight bits wide or as wide as the
-- address, whichever is less. We use it with the the indirect load
-- operations ld (IX),A and ld A,(IX). If the address is less than eight 
-- bits long, the lower bits of IX will be used as the address. If the 
-- address is greater than eight bits, all of IX will be used and the upper 
-- bits will be filled with ones. 
	constant ix_addr_len : positive := min_int(addr_len, data_len);
	subtype ix_reg_type is std_logic_vector(ix_addr_len-1 downto 0);
	signal reg_IX : ix_reg_type;

-- The flags are bits in the Flag Register, but we work with them as separate
-- boolean signals so as to simplify our code. We have Zero (Z), Carry (C),
-- and Interrupt Disable (I) flags.
	signal flag_Z, flag_C, flag_I : boolean;

-- The Stack Pointer points to the next empty location on the stack.
-- When we push a value, we write to this location and increment the
-- stack pointer. When we pop a value, we decrement the stack pointer
-- and then read from the stack.
	constant stack_depth : positive := 2**sp_len;
	constant stack_width : positive := max_int(data_len, addr_len);
	type stack_type is array (0 to stack_depth-1)
		of std_logic_vector(stack_width-1 downto 0);
	signal stack_mem : stack_type;
	signal reg_SP : std_logic_vector(sp_len-1 downto 0);
	signal stack_data_out : std_logic_vector(stack_width-1 downto 0);
	signal stack_data_in : std_logic_vector(stack_width-1 downto 0);
	signal WRST : boolean; -- Write Stack
	signal IOEN : boolean;	-- Enable Memory Access
	attribute syn_keep of WRST, IOEN : signal is true;
	attribute nomerge of WRST, IOEN : signal is "";	
	
-- This signal is the one the MCU sets on the rising edge of CK to
-- indicate that it is executing an interrupt routine. We will delay
-- until the falling edge of CK to make ISRV.
	signal RISRV : boolean;
	
-- The state values.
	signal state : integer range 0 to 2;
	constant read_opcode : integer := 0;
	constant read_stack : integer := 1;
	constant incr_pc : integer := 2;
		
begin 

-- The stack is a separate memory of width equal to the greater of the
-- data and operand widths.
	Stack : process (all)
	begin
		if rising_edge(CK) then
			if WRST then
				stack_mem(to_integer(unsigned(reg_SP))) <= stack_data_in;
			end if;
		end if;
	end process;
	stack_data_out <= stack_mem(to_integer(unsigned(reg_SP)));
	
-- Global opcode and operand signals separate the top and bottom sections
-- of the instruction that is currently output from the instruction memory.
	opcode <= prog_data(instr_len-1 downto instr_len-opcode_len);
	operand <= prog_data(addr_len-1 downto 0);

-- The Central Processing Unit reads and writes from instruction, process, and 
-- stack memory.
	MCU : process (all) is
	variable next_A : data_type;
	variable next_flag_Z, next_flag_C, next_flag_I : boolean;
	variable next_PC : operand_type;
	variable next_IX : ix_reg_type;
	variable next_SP : std_logic_vector(sp_len-1 downto 0);
	variable next_RISRV : boolean;
	variable next_state : integer range 0 to 2;
						
	begin

		-- Initialize the processor state, registers, and program counter.
		if (RESET ='1') then 
			state <= read_opcode;
			prog_cntr <= std_logic_vector(to_unsigned(start_pc,addr_len)); 
			reg_SP <= (others => '0'); 
			reg_A <= (others => '0');
			reg_IX <= (others => '0');
			flag_Z <= false;
			flag_C <= false;
			flag_I <= false;
			RISRV <= false;
			
		-- Otherwise we respond to the rising edge of CK.
		elsif rising_edge(CK) and CKEN then
		
			-- Define default next values. We end up stating explicitly what
			-- the next state and next program counter will be.
			next_state := read_opcode;
			next_PC := std_logic_vector(unsigned(prog_cntr)+1);
			next_A := reg_A;
			next_SP := reg_SP;
			next_IX := reg_IX;
			next_flag_C := flag_C;
			next_flag_Z := flag_Z;
			next_flag_I := flag_I;
			next_RISRV := RISRV;
			-- Decode the instruction. Most instructions execute in one clock
			-- cycle, but some stack operations require additional cycles.
			if (state = read_opcode) then
					
				-- We handle an interrupt pushing the program counter onto the 
				-- stack and at the same time loading the program counter with
				-- the interrupt vector. We set the I flag to disable further
				-- interrupts. The interrupt routine must do something to clear 
				-- the Interrupt Request signal (IRQ) or else the main process 
				-- will be interrupted again upon return. The interrupt routine 
				-- should use the return from interrupt instruction (ret_int or 
				-- "rti"), which will clear flag_I upon return. Clock Cycles = 1.
				if IRQ and (not flag_I) then
					next_SP := std_logic_vector(unsigned(reg_SP)+1);
					next_flag_I := true;
					next_state := read_opcode;
					next_PC := std_logic_vector(to_unsigned(interrupt_pc,addr_len));
					next_RISRV := true;
					
				-- This is not an interrupt, so we are going to decode the 
				-- instruction, which is made up of an opcode and an operand.
				else
					case opcode is
					
					-- Return from interrupt, we start by decrementing the stack pointer 
					-- and freezing the program counter. Clock Cycles = 2.
					when ret_int =>
						next_SP := std_logic_vector(unsigned(reg_SP)-1);
						next_state := read_stack;
						next_PC := prog_cntr;
				
					-- Direct eight-bit read operations using operand as address. Clock 
					-- Cycles = 1.
					when ld_A_m =>
						next_A := mcu_data_in;
						next_state := read_opcode;
						next_PC := std_logic_vector(unsigned(prog_cntr)+1);
						
					-- Indirect eight-bit write operations using IX as address. Clock 
					-- Cycles = 1.
					when ld_IX_A =>
						next_state := read_opcode;
						next_PC := std_logic_vector(unsigned(prog_cntr)+1);

					-- Indirect eight-bit read operations using IX as address. Clock 
					-- Cycles = 1.
					when ld_A_IX =>
						next_A := mcu_data_in;
						next_state := read_opcode;
						next_PC := std_logic_vector(unsigned(prog_cntr)+1);
						
					-- Direct eight-bit write operations using operand as address. Clock 
					-- Cycles = 1.
					when ld_m_A =>
						next_state := read_opcode;
						next_PC := std_logic_vector(unsigned(prog_cntr)+1);

					-- Push operations for the eight-bit registers A, IX and F.	Clock 
					-- Cycles =	1.
					when push_A | push_IX | push_F => 
						next_SP := std_logic_vector(unsigned(reg_SP)+1);
						next_state := read_opcode;
						next_PC := std_logic_vector(unsigned(prog_cntr)+1);
					
					-- Pop instructions for eight-bit registers. Clock Cycles = 2.
					when pop_A | pop_IX | pop_F =>
						next_SP := std_logic_vector(unsigned(reg_SP)-1);
						next_state := read_stack;	
						next_PC := prog_cntr;
						
					-- Add and subtract. Set Z and C flags. Clock Cycles = 1. 
					when add_A_m | sub_A_m | adc_A_m | sbc_A_m =>
						next_A := alu_out;
						next_flag_Z := (unsigned(alu_out) = 0);
						next_flag_C := alu_cout;
						next_state := read_opcode;
						next_PC := std_logic_vector(unsigned(prog_cntr)+1);

					-- Eight-bit logical AND. Sets the Z flag only. Clock Cycles = 1.
					when and_A_m  => 
						next_A := alu_out;
						next_flag_Z := (unsigned(alu_out) = 0);
						next_state := read_opcode;
						next_PC := std_logic_vector(unsigned(prog_cntr)+1);

					-- Eight-bit logical OR. Sets the Z flag only. Clock Cycles = 1.
					when or_A_m  => 
						next_A := alu_out;
						next_flag_Z := (unsigned(alu_out) = 0);
						next_state := read_opcode;
						next_PC := std_logic_vector(unsigned(prog_cntr)+1);

					-- Eight-bit logical XOR. Sets the Z flag only. Clock Cycles = 1.
					when xor_A_m  => 
						next_A := alu_out;
						next_flag_Z := (unsigned(alu_out) = 0);
						next_state := read_opcode;
						next_PC := std_logic_vector(unsigned(prog_cntr)+1);

					-- Rotate left. Set C flag. Clock Cycles = 1.
					when rl_A =>
						next_A := alu_out;
						next_flag_C := alu_cout;
						next_state := read_opcode;
						next_PC := std_logic_vector(unsigned(prog_cntr)+1);
						
					-- Rotate right. Set C flag. Clock Cycles = 1.
					when rr_A =>
						next_A := alu_out;
						next_flag_C := alu_cout;
						next_state := read_opcode;
						next_PC := std_logic_vector(unsigned(prog_cntr)+1);
						
					-- Clear arithmetic flags: a single instruction clears the zero (Z), 
					-- and carry (C) flags, but not the interrupt (I) flag;
					when clr_aflg =>
						next_flag_Z := false;
						next_flag_C := false;
						next_state := read_opcode;
						next_PC := std_logic_vector(unsigned(prog_cntr)+1);

					-- Clear interrupt flag, so as to enable interrupts.
					when clr_iflg =>
						next_flag_I := false;
						next_state := read_opcode;
						next_PC := std_logic_vector(unsigned(prog_cntr)+1);

					-- Set interrupt flag, so as to disable interrupts.
					when set_iflg =>
						next_flag_I := true;
						next_state := read_opcode;
						next_PC := std_logic_vector(unsigned(prog_cntr)+1);
						
					-- Call a subroutine. We push the program counter onto the stack and
					-- jump to the instruction memory location given by the operand. Clock 
					-- Cycles = 1.
					when call_nn =>
						next_SP := std_logic_vector(unsigned(reg_SP)+1);
						next_state := read_opcode;
						next_PC := operand;

					-- Return from subroutine, we start by decremending the stack
					-- pointer and freezing the program counter. After that we 
					-- will restore the program counter from the stack, and then
					-- increment the program counter. Clock Cycles = 3.
					when ret_cll =>
						next_SP := std_logic_vector(unsigned(reg_SP)-1);
						next_state := read_stack;
						next_PC := prog_cntr;

					-- Decide if we should jump to the address specified by the operand. 
					-- If so, we will jump immediately by loading the program counter with 
					-- a new value. Clock Cycles = 1.
					when jp_nn | jp_z_nn | jp_nz_nn | jp_c_nn | jp_nc_nn=>
						if (opcode = jp_nn) or 
							((opcode = jp_z_nn) and flag_Z) or
							((opcode = jp_nz_nn) and (not flag_Z)) or
							((opcode = jp_c_nn) and flag_C) or
							((opcode = jp_nc_nn) and (not flag_C)) then
							next_PC := operand;
						else 
							next_PC := std_logic_vector(unsigned(prog_cntr)+1);
						end if;
						next_state := read_opcode;
					
					-- Increment the index register. Clock Cycles = 1.
					when inc_IX =>
						next_IX := std_logic_vector(unsigned(reg_IX)+1);
						next_PC := std_logic_vector(unsigned(prog_cntr)+1);
						next_state := read_opcode;

					-- Decrement the index register. Clock Cycles = 1.
					when dec_IX =>
						next_IX := std_logic_vector(unsigned(reg_IX)-1);
						next_PC := std_logic_vector(unsigned(prog_cntr)+1);
						next_state := read_opcode;
						
					-- Let the defaults stand;
					when others => null;					
						
					end case;
				end if;
				
			-- Read the value pointed to by the stack pointer and do what our opcode
			-- tells us we should do with it.
			elsif (state = read_stack) then			
				case opcode is
				
				-- For the pop instructions, we take the stack value and load into a
				-- flag register or accumulator.
				when pop_A | pop_IX | pop_F =>
					case opcode is
						when pop_A => 
							next_A := stack_data_out(data_len-1 downto 0);
						when pop_IX => 
							next_IX := stack_data_out(ix_addr_len-1 downto 0);
						when pop_F => 
							next_flag_I := (stack_data_out(2) = '1');
							next_flag_C := (stack_data_out(1) = '1');		
							next_flag_Z := (stack_data_out(0) = '1');
						when others => null;
					end case;
					next_PC := std_logic_vector(unsigned(prog_cntr)+1);
					next_state := read_opcode;
					
				-- Read the program counter from the stack. After this, we are going
				-- to increment the counter.
				when ret_cll =>
					next_PC := stack_data_out(addr_len-1 downto 0);
					next_state := incr_pc;	
					
				-- Read the program counter from the stack and continue execution.
				when ret_int =>
					next_PC := stack_data_out(addr_len-1 downto 0);
					next_flag_I := false;
					next_RISRV := false;
					next_state := read_opcode;
					
				-- Let the defaults stand;
				when others => null;

				end case;
							
			-- Increment the program counter following a return from a
			-- subroutine, so that execution resumes at the instruction
			-- following the call.
			elsif (state = incr_pc) then
				next_state := read_opcode;
				next_PC := std_logic_vector(unsigned(prog_cntr)+1);	

			end if;
									
			-- Assert the new state, program counter, and register values for the next clock 
			-- cycle.
			prog_cntr <= next_PC; 
			state <= next_state;					
			reg_A <= next_A;
			reg_SP <= next_SP;
			reg_IX <= next_IX;
			flag_C <= next_flag_C;
			flag_Z <= next_flag_Z;
			flag_I <= next_flag_I;
			RISRV <= next_RISRV;
		end if;
	end process;
	
-- Enable memory access when CKEN is asserted and RESET is not.
	IOEN <= CKEN and (RESET = '0');

-- Calculate the Read Data Strobe.
	RDS <= IOEN and (state = read_opcode)
		and not (IRQ and not flag_I)
		and (
			(opcode = ld_A_IX) or
			(opcode = ld_A_m) or
			(opcode = add_A_m) or
			(opcode = adc_A_m) or
			(opcode = sub_A_m) or
			(opcode = sbc_A_m) or
			(opcode = and_A_m) or
			(opcode = or_A_m) or
			(opcode = xor_A_m)
		);
	
-- Here we have combinatorial logic that produces various MCU signals.
	MCU_MUX : process (all) is
	begin		
		mcu_addr <= operand;
		mcu_data_out <= reg_A;
		stack_data_in <= (others => '1');
		WDS <= false;
		WRST <= false;
		
		if IRQ and (not flag_I) and (state = read_opcode) then
			stack_data_in(addr_len-1 downto 0) <= prog_cntr;
			WRST <= IOEN;
		else
			case opcode is
			
			when ld_m_A =>
				if (state = read_opcode) then
					WDS <= IOEN;
				end if;
			
			when ld_IX_A =>
				if (state = read_opcode) then
					WDS <= IOEN;
				end if;
				mcu_addr <= (others => '1');
				mcu_addr(ix_addr_len-1 downto 0) <= reg_IX;

			when ld_A_IX =>
				mcu_addr <= (others => '1');
				mcu_addr(ix_addr_len-1 downto 0) <= reg_IX;
	
			when push_A =>
				stack_data_in(data_len-1 downto 0) <= reg_A;
				if (state = read_opcode) then
					WRST <= IOEN;
				end if;

			when push_IX =>
				stack_data_in(ix_addr_len-1 downto 0) <= reg_IX;
				if (state = read_opcode) then
					WRST <= IOEN;
				end if;

			when push_F =>
				stack_data_in(2) <= to_std_logic(flag_I);
				stack_data_in(1) <= to_std_logic(flag_C);
				stack_data_in(0) <= to_std_logic(flag_Z);
				if (state = read_opcode) then
					WRST <= IOEN;
				end if;
				
			when call_nn =>
				stack_data_in(addr_len-1 downto 0) <= prog_cntr;
				if (state = read_opcode) then
					WRST <= IOEN;
				end if;

			when others =>
				null;
			
			end case;
		end if;

		alu_in_x <= reg_A;
		alu_in_y <= mcu_data_in;
		alu_cin <= false;
		alu_ctrl <= alu_cmd_add;
		
		case opcode is
		
		when add_A_m =>
			alu_cin <= false;
			alu_ctrl <= alu_cmd_add;
				
		when adc_A_m =>
			alu_cin <= flag_C;
			alu_ctrl <= alu_cmd_add;
				
		when sub_A_m =>
			alu_cin <= false;
			alu_ctrl <= alu_cmd_sub;
				
		when sbc_A_m =>
			alu_cin <= flag_C;
			alu_ctrl <= alu_cmd_sub;

		when and_A_m =>
			alu_ctrl <= alu_cmd_and;
		
		when or_A_m =>
			alu_ctrl <= alu_cmd_or;
						
		when xor_A_m =>
			alu_ctrl <= alu_cmd_xor;
			
		when rr_A =>
			alu_cin <= flag_C;
			alu_ctrl <= alu_cmd_rr;
			
		when rl_A =>
			alu_cin <= flag_C;
			alu_ctrl <= alu_cmd_rl;
			
		when others =>
			null;
		
		end case;
end process;

-- The Arithmetic Logic Unit provides an eight-bit adder-subtractor with 
-- carry in and carry out, as well as logical operations AND, OR, and XOR.
	ALU : process (all) is
	variable result : unsigned(data_len downto 0);
	variable inx, iny : unsigned(data_len-1 downto 0); 
	begin 
		inx := unsigned(alu_in_x);
		iny := unsigned(alu_in_y);
		result := ('0' & inx) + ('0' & iny);
		
		case alu_ctrl is
		
		-- Add X and Y with Carry
		when alu_cmd_add =>
			if alu_cin then 
				result := ('0' & inx) + ('0' & iny) + 1;
			else 
				result := ('0' & inx) + ('0' & iny); 
			end if;
			
		-- Subtract Y from X with Borrow
		when alu_cmd_sub =>
			if alu_cin then 
				result := ('0' & inx) - ('0' & iny) - 1;
			else 
				result := ('0' & inx) - ('0' & iny); 
			end if;
			
		-- Bit-Wise Exclusive OR of A and B
		when alu_cmd_xor =>
			result := '0' & (inx xor iny);
			
		-- Bit-Wise OR of A and B
		when alu_cmd_or =>
			result := '0' & (inx or iny);
					
		-- Bit-Wise Logical AND of X and Y
		when alu_cmd_and =>
			result := '0' & (inx and iny);
					
		-- Rotate Left of X.
		when alu_cmd_rl  => 
			result(data_len downto 1) := inx(data_len-1 downto 0);
			result(0) := to_std_logic(alu_cin);	
			
		-- Rotate Right of X
		when alu_cmd_rr  =>
			result(data_len-1) := to_std_logic(alu_cin);
			result(data_len-2 downto 0) := inx(data_len-1 downto 1);
			result(data_len) := inx(0);		
			
		-- Let the default values stand.
		when others =>
			null;
			
		end case;
		
		alu_out <= std_logic_vector(result(data_len-1 downto 0));
		alu_cout <= result(data_len) = '1';
	end process;

-- Delay RISRV from the rising edge of CK to the falling edge
-- to produce ISRV. This delay operates independently of CKEN,
-- allowing external clock control logic to detect interrupt
-- entry and completion.
	ISRV_Delay : process (all) is
	begin
		if (RESET = '1') then
			ISRV <= false;
		elsif falling_edge(CK) then
			ISRV <= RISRV;
		end if;
	end process;
end behavior;

