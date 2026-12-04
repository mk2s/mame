// license:BSD-3-Clause
// copyright-holders:Peter Trauner
/* Assumptions:
   result = left + right + c
   SBC is like ADC with inverted carry and right side
   (decrement, compare the same as in 6502)
*/
uint8_t lh5801_cpu_device::lh5801_add_generic(int left, int right, int carry)
{
	int res = left + right + carry;
	int c = res & 0x100;
	int v = ((left & 0x7f) + (right & 0x7f) + carry) & 0x80;

	m_t &= ~(H | V | Z | C);

	if (!(res & 0xff)) m_t |= Z;
	if (c) m_t|=C;
	if (((left & 0xf) + (right & 0xf) + carry) & 0x10) m_t |= H;
	if ((c && !v) || (!c && v)) m_t |= V;

	return res;
}

uint16_t lh5801_cpu_device::lh5801_readop_word()
{
	uint16_t r = trd(0, P++) << 8;
	r |= trd(0, P++);
	return r;
}


void lh5801_cpu_device::lh5801_adc(uint8_t data)
{
	m_a=lh5801_add_generic(m_a, data, m_t & C);
}

void lh5801_cpu_device::lh5801_add_mem(int space, int addr, uint8_t data)
{
	int v = lh5801_add_generic(trd(space, addr), data, 0);
	twr(space, addr, v);
}

void lh5801_cpu_device::lh5801_adr(PAIR *reg)
{
	reg->b.l = lh5801_add_generic(reg->b.l, m_a, 0);
	if (m_t & C)
	{
		reg->b.h++;
	}
}

void lh5801_cpu_device::lh5801_sbc(uint8_t data)
{
	m_a = lh5801_add_generic(m_a, data ^ 0xff, m_t & C);
}

void lh5801_cpu_device::lh5801_cpa(uint8_t a, uint8_t b)
{
	lh5801_add_generic(a, b ^ 0xff, 1);
}

uint8_t lh5801_cpu_device::lh5801_decimaladd_generic(int left, int right, int carry)
{
	int res = lh5801_add_generic(left, right, carry);

	//DA values taken from official documentation
	uint8_t da;
	if (!(m_t & C) && !(m_t & H))
		da = 0x9a;
	else if (!(m_t & C) &&  (m_t & H))
		da = 0xa0;
	else if ((m_t & C) && !(m_t & H))
		da = 0xfa;
	else    //if ((m_t & C) && (m_t & H))
		da = 0x00;

	return res + da;
}

void lh5801_cpu_device::lh5801_dca(uint8_t data)
{
	m_a += 0x66; // taken from official documentation
	m_a = lh5801_decimaladd_generic(m_a, data, m_t & C);
}

void lh5801_cpu_device::lh5801_dcs(uint8_t data)
{
	m_a = lh5801_decimaladd_generic(m_a, data ^ 0xff, m_t & C);
}

void lh5801_cpu_device::lh5801_and(uint8_t data)
{
	m_a &= data;
	m_t &= ~Z;
	if (!m_a)
	{
		m_t |= Z;
	}
}

void lh5801_cpu_device::lh5801_and_mem(int space, int addr, uint8_t data)
{
	data &= trd(space, addr);
	m_t &= ~Z;
	if (!data)
	{
		m_t |= Z;
	}
	twr(space, addr, data);
}

void lh5801_cpu_device::lh5801_bit(uint8_t a, uint8_t b)
{
	m_t &= ~Z;
	if (!(a & b))
	{
		m_t |= Z;
	}
}

void lh5801_cpu_device::lh5801_eor(uint8_t data)
{
	m_a ^= data;
	m_t &= ~Z;
	if (!m_a)
	{
		m_t |= Z;
	}
}

void lh5801_cpu_device::lh5801_ora(uint8_t data)
{
	m_a |= data;
	m_t &= ~Z;
	if (!m_a)
	{
		m_t |= Z;
	}
}

void lh5801_cpu_device::lh5801_ora_mem(int space, int addr, uint8_t data)
{
	data |= trd(space, addr);
	m_t &= ~Z;
	if (!data)
	{
		m_t |= Z;
	}
	twr(space, addr, data);
}

void lh5801_cpu_device::lh5801_lda(uint8_t data)
{
	m_a = data;
	m_t &= ~Z;
	if (!m_a)
	{
		m_t |= Z;
	}
}

void lh5801_cpu_device::lh5801_lde(PAIR *reg)
{
	// or z flag depends on reg
	m_a = trd(0, reg->w.l--);
	m_t &= ~Z;
	if (!m_a)
	{
		m_t |= Z;
	}
}

void lh5801_cpu_device::lh5801_sde(PAIR *reg)
{
	twr(0, reg->w.l--, m_a);
}

void lh5801_cpu_device::lh5801_lin(PAIR *reg)
{
	// or z flag depends on reg
	m_a = trd(0, reg->w.l++);
	m_t &= ~Z;
	if (!m_a)
	{
		m_t |= Z;
	}
}

void lh5801_cpu_device::lh5801_sin(PAIR *reg)
{
	twr(0, reg->w.l++, m_a);
}

void lh5801_cpu_device::lh5801_dec(uint8_t *adr)
{
	*adr = lh5801_add_generic(*adr, 0xff, 0);
}

void lh5801_cpu_device::lh5801_inc(uint8_t *adr)
{
	*adr = lh5801_add_generic(*adr, 1, 0);
}

void lh5801_cpu_device::lh5801_pop()
{
	S++;
	m_a = trd(0, S);
	m_t &= ~Z;
	if (!m_a)
	{
		m_t |= Z;
	}
}

void lh5801_cpu_device::lh5801_pop_word(PAIR *reg)
{
	reg->w.l = (trd(0, S + 1) << 8) | trd(0, S + 2);
	S += 2;
	// z flag?
}

void lh5801_cpu_device::lh5801_rtn()
{
	P = (trd(0, S + 1) << 8) | trd(0, S + 2);
	S += 2;
}

void lh5801_cpu_device::lh5801_rti()
{
	P = (trd(0, S + 1) << 8) | trd(0, S + 2);
	m_t = trd(0, S + 3);
	S += 3;
}

void lh5801_cpu_device::lh5801_push(uint8_t data)
{
	twr(0, S--, data);
}

void lh5801_cpu_device::lh5801_push_word(uint16_t data)
{
	twr(0, S--, data & 0xff);
	twr(0, S--, data >> 8);
}

void lh5801_cpu_device::lh5801_jmp(uint16_t adr)
{
	P = adr;
}

void lh5801_cpu_device::lh5801_branch_plus(int taken)
{
	uint8_t t = trd(0, P++);
	if (taken)
	{
		m_icount -= 3;
		P += t;
	}
}

void lh5801_cpu_device::lh5801_branch_minus(int taken)
{
	uint8_t t = trd(0, P++);
	if (taken)
	{
		m_icount -= 3;
		P -= t;
	}
}

void lh5801_cpu_device::lh5801_lop()
{
	uint8_t t = trd(0, P++);
	m_icount -= 8;
	if (UL--)
	{
		m_icount -= 3;
		P -= t;
	}
}

void lh5801_cpu_device::lh5801_sjp()
{
	uint16_t n = lh5801_readop_word();
	lh5801_push_word(P);
	P = n;
}

void lh5801_cpu_device::lh5801_vector(int taken, int nr)
{
	if (taken)
	{
		lh5801_push_word(P);
		P = trd(0, 0xff00 + nr) << 8;
		P |= trd(0, 0xff00 + nr + 1);
		m_icount -= 13;
	}
	m_t &= ~Z; // after the jump?
}

void lh5801_cpu_device::lh5801_aex()
{
	m_a = (m_a << 4) | (m_a >> 4);
	// flags?
}

void lh5801_cpu_device::lh5801_drl(int space, int adr)
{
	uint16_t t = m_a | (trd(space, adr) << 8);
	m_a = t >> 8;
	twr(space, adr, t >> 4);
}

void lh5801_cpu_device::lh5801_drr(int space, int adr)
{
	uint16_t t = trd(space, adr) | (m_a << 8);
	m_a = t;
	twr(space, adr, t >> 4);
}

void lh5801_cpu_device::lh5801_rol()
{
	int n = m_a;
	m_a = (n << 1) | (m_t & C);
	m_t &= ~(H | V | Z | C);
	if (n & 0x80)
		m_t |= C;
	if (!m_a)
		m_t |= Z;
	if (m_a & 0x10)
		m_t |= H;
	if ((BIT(n, 6) && !BIT(n, 7)) || (!BIT(n, 6) && BIT(n, 7)))
		m_t |= V;
}

void lh5801_cpu_device::lh5801_ror()
{
	int n = m_a;
	m_a = (n | ((m_t & C) << 8)) >> 1;
	m_t &= ~(H | V | Z | C);
	if (n & 0x01)
		m_t |= C;
	if (!m_a)
		m_t |= Z;
	if (m_a & 0x08)
		m_t |= H;
	if ((BIT(n, 0) && BIT(m_a, 1)) || (BIT(m_a, 0) && BIT(n, 1)))
		m_t |= V;
}

void lh5801_cpu_device::lh5801_shl()
{
	int n = m_a;
	m_a <<= 1;
	m_t &= ~(H | V | Z | C);
	if (n & 0x80)
		m_t |= C;
	if (!m_a)
		m_t |= Z;
	if (m_a & 0x10)
		m_t |= H;
	if ((BIT(n, 6) && !BIT(n, 7)) || (!BIT(n, 6) && BIT(n, 7)))
		m_t |= V;
}

void lh5801_cpu_device::lh5801_shr()
{
	int n = m_a;
	m_a >>= 1;
	m_t &= ~(H | V | Z | C);
	if (n & 0x01)
		m_t |= C;
	if (!m_a)
		m_t |= Z;
	if (m_a & 0x08)
		m_t |= H;
	if ((BIT(n, 0) && BIT(m_a, 1)) || (BIT(m_a, 0) && BIT(n, 1)))
		m_t |= V;
}

void lh5801_cpu_device::lh5801_am(int value)
{
	m_tm = value;
}

void lh5801_cpu_device::lh5801_ita()
{
	m_a = m_in_func();
	m_t &= ~Z;
	if (!m_a)
	{
		m_t |= Z;
	}
}

void lh5801_cpu_device::lh5801_instruction_fd()
{
	int adr;

	int oper = trd(0, P++);
	switch (oper)
	{
	case 0x01:
		lh5801_sbc(trd(1, X));
		m_icount -= 11;
		break;
	case 0x03:
		lh5801_adc(trd(1, X));
		m_icount -= 11;
		break;
	case 0x05:
		lh5801_lda(trd(1, X));
		m_icount -= 10;
		break;
	case 0x07:
		lh5801_cpa(m_a, trd(1, X));
		m_icount -= 11;
		break;
	case 0x08: // TODO: What does this opcode actually do?
		X = X;
		m_icount -= 11;
		break;
	case 0x09:
		lh5801_and(trd(1, X));
		m_icount -= 11;
		break;
	case 0x0a:
		lh5801_pop_word(&m_x);
		m_icount -= 15;
		break;
	case 0x0b:
		lh5801_ora(trd(1, X));
		m_icount -= 11;
		break;
	case 0x0c:
		lh5801_dcs(trd(1, X));
		m_icount -= 17;
		break;
	case 0x0d:
		lh5801_eor(trd(1, X));
		m_icount -= 11;
		break;
	case 0x0e:
		twr(1, X, m_a);
		m_icount -= 10;
		break;
	case 0x0f:
		lh5801_bit(trd(1, X), m_a);
		m_icount -= 11;
		break;
	case 0x11:
		lh5801_sbc(trd(1, Y));
		m_icount -= 11;
		break;
	case 0x13:
		lh5801_adc(trd(1, Y));
		m_icount -= 11;
		break;
	case 0x15:
		lh5801_lda(trd(1, Y));
		m_icount -= 10;
		break;
	case 0x17:
		lh5801_cpa(m_a, trd(1, Y));
		m_icount -= 11;
		break;
	case 0x18:
		X = Y;
		m_icount -= 11;
		break;
	case 0x19:
		lh5801_and(trd(1, Y));
		m_icount -= 11;
		break;
	case 0x1a:
		lh5801_pop_word(&m_y);
		m_icount -= 15;
		break;
	case 0x1b:
		lh5801_ora(trd(1, Y));
		m_icount -= 11;
		break;
	case 0x1c:
		lh5801_dcs(trd(1, Y));
		m_icount -= 17;
		break;
	case 0x1d:
		lh5801_eor(trd(1, Y));
		m_icount -= 11;
		break;
	case 0x1e: twr(1, Y,m_a);
		m_icount -= 10;
		break;
	case 0x1f:
		lh5801_bit(trd(1, Y),m_a);
		m_icount -= 11;
		break;
	case 0x21:
		lh5801_sbc(trd(1, U));
		m_icount -= 11;
		break;
	case 0x23:
		lh5801_adc(trd(1, U));
		m_icount -= 11;
		break;
	case 0x25:
		lh5801_lda(trd(1, U));
		m_icount -= 10;
		break;
	case 0x27:
		lh5801_cpa(m_a, trd(1, U));
		m_icount -= 11;
		break;
	case 0x28:
		X = U;
		m_icount -= 11;
		break;
	case 0x29:
		lh5801_and(trd(1, U));
		m_icount -= 11;
		break;
	case 0x2a:
		lh5801_pop_word(&m_u);
		m_icount -= 15;
		break;
	case 0x2b:
		lh5801_ora(trd(1, U));
		m_icount -= 11;
		break;
	case 0x2c:
		lh5801_dcs(trd(1, U));
		m_icount -= 17;
		break;
	case 0x2d:
		lh5801_eor(trd(1, U));
		m_icount -= 11;
		break;
	case 0x2e: twr(1, U,m_a);
		m_icount -= 10;
		break;
	case 0x2f:
		lh5801_bit(trd(1, U),m_a);
		m_icount -= 11;
		break;
	case 0x40:
		lh5801_inc(&XH);
		m_icount -= 9;
		break;
	case 0x42:
		lh5801_dec(&XH);
		m_icount -= 9;
		break;
	case 0x48:
		X = S;
		m_icount -= 11;
		break;
	case 0x49:
		lh5801_and_mem(1, X, trd(0, P++));
		m_icount -= 17;
		break;
	case 0x4a: // What does this opcode actually do?
		X = X;
		m_icount -= 11;
		break;
	case 0x4b:
		lh5801_ora_mem(1, X, trd(0, P++));
		m_icount -= 17;
		break;
	case 0x4c: /*off*/
		m_bf = 0;
		m_icount -= 8;
		break;
	case 0x4d:
		lh5801_bit(trd(1, X), trd(0, P++));
		m_icount -= 14;
		break;
	case 0x4e:
		S = X;
		m_icount -= 11;
		break;
	case 0x4f:
		lh5801_add_mem(1, X, trd(0, P++));
		m_icount -= 17;
		break;
	case 0x50:
		lh5801_inc(&YH);
		m_icount -= 9;
		break;
	case 0x52:
		lh5801_dec(&YH);
		m_icount -= 9;
		break;
	case 0x58:
		X = P;
		m_icount -= 11;
		break;
	case 0x59:
		lh5801_and_mem(1, Y, trd(0, P++));
		m_icount -= 17;
		break;
	case 0x5a:
		Y = X;
		m_icount -= 11;
		break;
	case 0x5b:
		lh5801_ora_mem(1, Y, trd(0, P++));
		m_icount -= 17;
		break;
	case 0x5d:
		lh5801_bit(trd(1, Y), trd(0, P++));
		m_icount -= 14;
		break;
	case 0x5e:
		lh5801_jmp(X);
		m_icount -= 11;
		break; // P=X
	case 0x5f:
		lh5801_add_mem(1, Y, trd(0, P++));
		m_icount -= 17;
		break;
	case 0x60:
		lh5801_inc(&UH);
		m_icount -= 9;
		break;
	case 0x62:
		lh5801_dec(&UH);
		m_icount -= 9;
		break;
	case 0x69:
		lh5801_and_mem(1, U, trd(0, P++));
		m_icount -= 17;
		break;
	case 0x6a:
		U = X;
		m_icount -= 11;
		break;
	case 0x6b:
		lh5801_ora_mem(1, U, trd(0, P++));
		m_icount -= 17;
		break;
	case 0x6d:
		lh5801_bit(trd(1, X), trd(0, P++));
		m_icount -= 14;
		break;
	case 0x6f:
		lh5801_add_mem(1, U, trd(0, P++));
		m_icount -= 17;
		break;
	case 0x81: /*sie*/
		m_t |= IE;
		m_icount -= 8;
		break;
	case 0x88:
		lh5801_push_word(X);
		m_icount -= 14;
		break;
	case 0x8a:
		lh5801_pop();
		m_icount -= 12;
		break;
	case 0x8c:
		lh5801_dca(trd(1, X));
		m_icount -= 19;
		break;
	case 0x8e:
		/*cdv clears internal divider*/
		m_icount -= 8;
		break;
	case 0x98:
		lh5801_push_word(Y);
		m_icount -= 14;
		break;
	case 0x9c:
		lh5801_dca(trd(1, Y));
		m_icount -= 19;
		break;
	case 0xa1:
		lh5801_sbc(trd(1, lh5801_readop_word()));
		m_icount -= 17;
		break;
	case 0xa3:
		lh5801_adc(trd(1, lh5801_readop_word()));
		m_icount -= 17;
		break;
	case 0xa5:
		lh5801_lda(trd(1, lh5801_readop_word()));
		m_icount -= 16;
		break;
	case 0xa7:
		lh5801_cpa(m_a, trd(1, lh5801_readop_word()));
		m_icount -= 17;
		break;
	case 0xa8:
		lh5801_push_word(U);
		m_icount -= 14;
		break;
	case 0xa9:
		lh5801_and(trd(1, lh5801_readop_word()));
		m_icount -= 17;
		break;
	case 0xaa:
		lh5801_lda(m_t);
		m_icount -= 9;
		break;
	case 0xab:
		lh5801_ora(trd(1, lh5801_readop_word()));
		m_icount -= 17;
		break;
	case 0xac:
		lh5801_dca(trd(1, U));
		m_icount -= 19;
		break;
	case 0xad:
		lh5801_eor(trd(1, lh5801_readop_word()));
		m_icount -= 17;
		break;
	case 0xae:
		twr(1, lh5801_readop_word(), m_a);
		m_icount -= 16;
		break;
	case 0xaf:
		lh5801_bit(trd(1, lh5801_readop_word()), m_a);
		m_icount -= 17;
		break;
	case 0xb1: /*hlt*/
		m_icount -= 8;
		break;
	case 0xba:
		lh5801_ita();
		m_icount -= 9;
		break;
	case 0xbe: /*rie*/
		m_t &= ~IE;
		m_icount -= 8;
		break;
	case 0xc0: /*rdp*/
		m_dp = 0;
		m_icount -= 8;
		break;
	case 0xc1:
		m_dp = 1; /*sdp*/
		m_icount -= 8;
		break;
	case 0xc8:
		lh5801_push(m_a);
		m_icount -= 11;
		break;
	case 0xca:
		lh5801_adr(&m_x);
		m_icount -= 11;
		break;
	case 0xcc:
		/*atp sends a to data bus*/
		m_icount -= 9;
		break;
	case 0xce:
		lh5801_am(m_a);
		m_icount -= 9;
		break;
	case 0xd3:
		lh5801_drr(1, X);
		m_icount -= 16;
		break;
	case 0xd7:
		lh5801_drl(1, X);
		m_icount -= 16;
		break;
	case 0xda:
		lh5801_adr(&m_y);
		m_icount -= 11;
		break;
	case 0xde:
		lh5801_am(m_a | 0x100);
		m_icount -= 9;
		break;
	case 0xea:
		lh5801_adr(&m_u);
		m_icount -= 11;
		break;
	case 0xe9:
		adr = lh5801_readop_word();
		lh5801_and_mem(1, adr, trd(0, P++));
		m_icount -= 23;
		break;
	case 0xeb:
		adr = lh5801_readop_word();
		lh5801_ora_mem(1, adr, trd(0, P++));
		m_icount -= 23;
		break;
	case 0xec:
		m_t = m_a;
		m_icount -= 9;
		break;
	case 0xed:
		adr = lh5801_readop_word();
		lh5801_bit(trd(1, adr), trd(0, P++));
		m_icount -= 20;
		break;
	case 0xef:
		adr = lh5801_readop_word();
		lh5801_add_mem(1, adr, trd(0, P++));
		m_icount -= 23;
		break;

	default:
		logerror("lh5801 illegal opcode at %04x fd(%02x)\n", P-2, oper);
	}
}

void lh5801_cpu_device::lh5801_instruction()
{
	int adr;

	int oper = trd(0, P++);
	switch (oper) {
	case 0x00:
		lh5801_sbc(XL);
		m_icount -= 6;
		break;
	case 0x01:
		lh5801_sbc(trd(0, X));
		m_icount -= 7;
		break;
	case 0x02:
		lh5801_adc(XL);
		m_icount -= 6;
		break;
	case 0x03:
		lh5801_adc(trd(0, X));
		m_icount -= 7;
		break;
	case 0x04:
		lh5801_lda(XL);
		m_icount -= 5;
		break;
	case 0x05:
		lh5801_lda(trd(0, X));
		m_icount -= 6;
		break;
	case 0x06:
		lh5801_cpa(m_a, XL);
		m_icount -= 6;
		break;
	case 0x07:
		lh5801_cpa(m_a, trd(0, X));
		m_icount -= 7;
		break;
	case 0x08:
		XH = m_a;
		m_icount -= 5;
		break;
	case 0x09:
		lh5801_and(trd(0, X));
		m_icount -= 7;
		break;
	case 0x0a:
		XL = m_a;
		m_icount -= 5;
		break;
	case 0x0b:
		lh5801_ora(trd(0, X));
		m_icount -= 7;
		break;
	case 0x0c:
		lh5801_dcs(trd(0, X));
		m_icount -= 13;
		break;
	case 0x0d:
		lh5801_eor(trd(0, X));
		m_icount -= 7;
		break;
	case 0x0e:
		twr(0, X,m_a);
		m_icount -= 6;
		break;
	case 0x0f:
		lh5801_bit(trd(0, X),m_a);
		m_icount -= 7;
		break;
	case 0x10:
		lh5801_sbc(YL);
		m_icount -= 6;
		break;
	case 0x11:
		lh5801_sbc(trd(0, Y));
		m_icount -= 7;
		break;
	case 0x12:
		lh5801_adc(YL);
		m_icount -= 6;
		break;
	case 0x13:
		lh5801_adc(trd(0, Y));
		m_icount -= 7;
		break;
	case 0x14:
		lh5801_lda(YL);
		m_icount -= 5;
		break;
	case 0x15:
		lh5801_lda(trd(0, Y));
		m_icount -= 6;
		break;
	case 0x16:
		lh5801_cpa(m_a, YL);
		m_icount -= 6;
		break;
	case 0x17:
		lh5801_cpa(m_a, trd(0, Y));
		m_icount -= 7;
		break;
	case 0x18:
		YH = m_a;
		m_icount -= 5;
		break;
	case 0x19:
		lh5801_and(trd(0, Y));
		m_icount -= 7;
		break;
	case 0x1a:
		YL = m_a;
		m_icount -= 5;
		break;
	case 0x1b:
		lh5801_ora(trd(0, Y));
		m_icount -= 7;
		break;
	case 0x1c:
		lh5801_dcs(trd(0, Y));
		m_icount -= 13;
		break;
	case 0x1d:
		lh5801_eor(trd(0, Y));
		m_icount -= 7;
		break;
	case 0x1e: twr(0, Y,m_a);
		m_icount -= 6;
		break;
	case 0x1f:
		lh5801_bit(trd(0, Y),m_a);
		m_icount -= 7;
		break;
	case 0x20:
		lh5801_sbc(UL);
		m_icount -= 6;
		break;
	case 0x21:
		lh5801_sbc(trd(0, U));
		m_icount -= 7;
		break;
	case 0x22:
		lh5801_adc(UL);
		m_icount -= 6;
		break;
	case 0x23:
		lh5801_adc(trd(0, U));
		m_icount -= 7;
		break;
	case 0x24:
		lh5801_lda(UL);
		m_icount -= 5;
		break;
	case 0x25:
		lh5801_lda(trd(0, U));
		m_icount -= 6;
		break;
	case 0x26:
		lh5801_cpa(m_a, UL);
		m_icount -= 6;
		break;
	case 0x27:
		lh5801_cpa(m_a, trd(0, U));
		m_icount -= 7;
		break;
	case 0x28:
		UH = m_a;
		m_icount -= 5;
		break;
	case 0x29:
		lh5801_and(trd(0, U));
		m_icount -= 7;
		break;
	case 0x2a:
		UL = m_a;
		m_icount -= 5;
		break;
	case 0x2b:
		lh5801_ora(trd(0, U));
		m_icount -= 7;
		break;
	case 0x2c:
		lh5801_dcs(trd(0, U));
		m_icount -= 13;
		break;
	case 0x2d:
		lh5801_eor(trd(0, U));
		m_icount -= 7;
		break;
	case 0x2e:
		twr(0, U, m_a);
		m_icount -= 6;
		break;
	case 0x2f:
		lh5801_bit(trd(0, U), m_a);
		m_icount -= 7;
		break;
	case 0x38: /*nop*/
		m_icount -= 5;
		break;
	case 0x40:
		lh5801_inc(&XL);
		m_icount -= 5;
		break;
	case 0x41:
		lh5801_sin(&m_x);
		m_icount -= 6;
		break;
	case 0x42:
		lh5801_dec(&XL);
		m_icount -= 5;
		break;
	case 0x43:
		lh5801_sde(&m_x);
		m_icount -= 6;
		break;
	case 0x44: X++;
		m_icount -= 5;
		break;
	case 0x45:
		lh5801_lin(&m_x);
		m_icount -= 6;
		break;
	case 0x46: X--;
		m_icount -= 5;
		break;
	case 0x47:
		lh5801_lde(&m_x);
		m_icount -= 6;
		break;
	case 0x48: XH=trd(0, P++);
		m_icount -= 6;
		break;
	case 0x49:
		lh5801_and_mem(0, X, trd(0, P++));
		m_icount -= 13;
		break;
	case 0x4a: XL=trd(0, P++);
		m_icount -= 6;
		break;
	case 0x4b:
		lh5801_ora_mem(0, X, trd(0, P++));
		m_icount -= 13;
		break;
	case 0x4c:
		lh5801_cpa(XH, trd(0, P++));
		m_icount -= 7;
		break;
	case 0x4d:
		lh5801_bit(trd(0, X), trd(0, P++));
		m_icount -= 10;
		break;
	case 0x4e:
		lh5801_cpa(XL, trd(0, P++));
		m_icount -= 7;
		break;
	case 0x4f:
		lh5801_add_mem(0, X, trd(0, P++));
		m_icount -= 13;
		break;
	case 0x50:
		lh5801_inc(&YL);
		m_icount -= 5;
		break;
	case 0x51:
		lh5801_sin(&m_y);
		m_icount -= 6;
		break;
	case 0x52:
		lh5801_dec(&YL);
		m_icount -= 5;
		break;
	case 0x53:
		lh5801_sde(&m_y);
		m_icount -= 6;
		break;
	case 0x54: Y++;
		m_icount -= 5;
		break;
	case 0x55:
		lh5801_lin(&m_y);
		m_icount -= 6;
		break;
	case 0x56: Y--;
		m_icount -= 5;
		break;
	case 0x57:
		lh5801_lde(&m_y);
		m_icount -= 6;
		break;
	case 0x58: YH=trd(0, P++);
		m_icount -= 6;
		break;
	case 0x59:
		lh5801_and_mem(0, Y, trd(0, P++));
		m_icount -= 13;
		break;
	case 0x5a: YL=trd(0, P++);
		m_icount -= 6;
		break;
	case 0x5b:
		lh5801_ora_mem(0, Y, trd(0, P++));
		m_icount -= 13;
		break;
	case 0x5c:
		lh5801_cpa(YH, trd(0, P++));
		m_icount -= 7;
		break;
	case 0x5d:
		lh5801_bit(trd(0, Y), trd(0, P++));
		m_icount -= 10;
		break;
	case 0x5e:
		lh5801_cpa(YL, trd(0, P++));
		m_icount -= 7;
		break;
	case 0x5f:
		lh5801_add_mem(0, Y, trd(0, P++));
		m_icount -= 13;
		break;
	case 0x60:
		lh5801_inc(&UL);
		m_icount -= 5;
		break;
	case 0x61:
		lh5801_sin(&m_u);
		m_icount -= 6;
		break;
	case 0x62:
		lh5801_dec(&UL);
		m_icount -= 5;
		break;
	case 0x63:
		lh5801_sde(&m_u);
		m_icount -= 6;
		break;
	case 0x64: U++;
		m_icount -= 5;
		break;
	case 0x65:
		lh5801_lin(&m_u);
		m_icount -= 6;
		break;
	case 0x66: U--;
		m_icount -= 5;
		break;
	case 0x67:
		lh5801_lde(&m_u);
		m_icount -= 6;
		break;
	case 0x68: UH=trd(0, P++);
		m_icount -= 6;
		break;
	case 0x69:
		lh5801_and_mem(0, U, trd(0, P++));
		m_icount -= 13;
		break;
	case 0x6a: UL=trd(0, P++);
		m_icount -= 6;
		break;
	case 0x6b:
		lh5801_ora_mem(0, U, trd(0, P++));
		m_icount -= 13;
		break;
	case 0x6c:
		lh5801_cpa(UH, trd(0, P++));
		m_icount -= 7;
		break;
	case 0x6d:
		lh5801_bit(trd(0, U), trd(0, P++));
		m_icount -= 10;
		break;
	case 0x6e:
		lh5801_cpa(UL, trd(0, P++));
		m_icount -= 7;
		break;
	case 0x6f:
		lh5801_add_mem(0, U, trd(0, P++));
		m_icount -= 13;
		break;
	case 0x80:
		lh5801_sbc(XH);
		m_icount -= 6;
		break;
	case 0x81:
		lh5801_branch_plus(!(m_t&C));
		m_icount -= 8;
		break;
	case 0x82:
		lh5801_adc(XH);
		m_icount -= 6;
		break;
	case 0x83:
		lh5801_branch_plus(m_t&C);
		m_icount -= 8;
		break;
	case 0x84:
		lh5801_lda(XH);
		m_icount -= 5;
		break;
	case 0x85:
		lh5801_branch_plus(!(m_t&H));
		m_icount -= 8;
		break;
	case 0x86:
		lh5801_cpa(m_a, XH);
		m_icount -= 6;
		break;
	case 0x87:
		lh5801_branch_plus(m_t&H);
		m_icount -= 8;
		break;
	case 0x88:
		lh5801_lop();
		break;
	case 0x89:
		lh5801_branch_plus(!(m_t&Z));
		m_icount -= 8;
		break;
	case 0x8a:
		lh5801_rti();
		m_icount -= 14;
		break;
	case 0x8b:
		lh5801_branch_plus(m_t&Z);
		m_icount -= 8;
		break;
	case 0x8c:
		lh5801_dca(trd(0, X));
		m_icount -= 15;
		break;
	case 0x8d:
		lh5801_branch_plus(!(m_t&V));
		m_icount -= 8;
		break;
	case 0x8e:
		lh5801_branch_plus(1);
		m_icount -= 5;
		break;
	case 0x8f:
		lh5801_branch_plus(m_t&V);
		m_icount -= 8;
		break;
	case 0x90:
		lh5801_sbc(YH);
		m_icount -= 6;
		break;
	case 0x91:
		lh5801_branch_minus(!(m_t&C));
		m_icount -= 8;
		break;
	case 0x92:
		lh5801_adc(YH);
		m_icount -= 6;
		break;
	case 0x93:
		lh5801_branch_minus(m_t&C);
		m_icount -= 8;
		break;
	case 0x94:
		lh5801_lda(YH);
		m_icount -= 5;
		break;
	case 0x95:
		lh5801_branch_minus(!(m_t&H));
		m_icount -= 8;
		break;
	case 0x96:
		lh5801_cpa(m_a, YH);
		m_icount -= 6;
		break;
	case 0x97:
		lh5801_branch_minus(m_t&H);
		m_icount -= 8;
		break;
	case 0x99:
		lh5801_branch_minus(!(m_t&Z));
		m_icount -= 8;
		break;
	case 0x9a:
		lh5801_rtn();
		m_icount -= 11;
		break;
	case 0x9b:
		lh5801_branch_minus(m_t&Z);
		m_icount -= 8;
		break;
	case 0x9c:
		lh5801_dca(trd(0, Y));
		m_icount -= 15;
		break;
	case 0x9d:
		lh5801_branch_minus(!(m_t&V));
		m_icount -= 8;
		break;
	case 0x9e:
		lh5801_branch_minus(1);
		m_icount -= 6;
		break;
	case 0x9f:
		lh5801_branch_minus(m_t&V);
		m_icount -= 8;
		break;
	case 0xa0:
		lh5801_sbc(UH);
		m_icount -= 6;
		break;
	case 0xa2:
		lh5801_adc(UH);
		m_icount -= 6;
		break;
	case 0xa1:
		lh5801_sbc(trd(0, lh5801_readop_word()));
		m_icount -= 13;
		break;
	case 0xa3:
		lh5801_adc(trd(0, lh5801_readop_word()));
		m_icount -= 13;
		break;
	case 0xa4:
		lh5801_lda(UH);
		m_icount -= 5;
		break;
	case 0xa5:
		lh5801_lda(trd(0, lh5801_readop_word()));
		m_icount -= 12;
		break;
	case 0xa6:
		lh5801_cpa(m_a, UH);
		m_icount -= 6;
		break;
	case 0xa7:
		lh5801_cpa(m_a, trd(0, lh5801_readop_word()));
		m_icount -= 13;
		break;
	case 0xa8: /*spv*/
		m_pv = 1;
		m_icount -= 4;
		break;
	case 0xa9:
		lh5801_and(trd(0, lh5801_readop_word()));
		m_icount -= 13;
		break;
	case 0xaa:
		S = lh5801_readop_word();
		m_icount -= 6;
		break;
	case 0xab:
		lh5801_ora(trd(0, lh5801_readop_word()));
		m_icount -= 13;
		break;
	case 0xac:
		lh5801_dca(trd(0, U));
		m_icount -= 15;
		break;
	case 0xad:
		lh5801_eor(trd(0, lh5801_readop_word()));
		m_icount -= 13;
		break;
	case 0xae:
		twr(0, lh5801_readop_word(), m_a);
		m_icount -= 12;
		break;
	case 0xaf:
		lh5801_bit(trd(0, lh5801_readop_word()), m_a);
		m_icount -= 13;
		break;
	case 0xb1:
		lh5801_sbc(trd(0, P++));
		m_icount -= 7;
		break;
	case 0xb3:
		lh5801_adc(trd(0, P++));
		m_icount -= 7;
		break;
	case 0xb5:
		lh5801_lda(trd(0, P++));
		m_icount -= 6;
		break;
	case 0xb7:
		lh5801_cpa(m_a, trd(0, P++));
		m_icount -= 7;
		break;
	case 0xb8: /*rpv*/
		m_pv = 0;
		m_icount -= 4;
		break;
	case 0xb9:
		lh5801_and(trd(0, P++));
		m_icount -= 7;
		break;
	case 0xba:
		lh5801_jmp(lh5801_readop_word());
		m_icount -= 12;
		break;
	case 0xbb:
		lh5801_ora(trd(0, P++));
		m_icount -= 7;
		break;
	case 0xbd:
		lh5801_eor(trd(0, P++));
		m_icount -= 7;
		break;
	case 0xbe:
		lh5801_sjp();
		m_icount -= 19;
		break;
	case 0xbf:
		lh5801_bit(m_a, trd(0, P++));
		m_icount -= 7;
		break;
	case 0xc1:
		lh5801_vector(!(m_t&C), trd(0, P++));
		m_icount -= 8;
		break;
	case 0xc3:
		lh5801_vector(m_t&C, trd(0, P++));
		m_icount -= 8;
		break;
	case 0xc5:
		lh5801_vector(!(m_t&H), trd(0, P++));
		m_icount -= 8;
		break;
	case 0xc7:
		lh5801_vector(m_t&H, trd(0, P++));
		m_icount -= 8;
		break;
	case 0xc9:
		lh5801_vector(!(m_t&Z), trd(0, P++));
		m_icount -= 8;
		break;
	case 0xcb:
		lh5801_vector(m_t & Z, trd(0, P++));
		m_icount -= 8;
		break;
	case 0xcd:
		lh5801_vector(1, trd(0, P++));
		m_icount -= 7;
		break;
	case 0xcf:
		lh5801_vector(m_t & V, trd(0, P++));
		m_icount -= 8;
		break;
	case 0xd1:
		lh5801_ror();
		m_icount -= 6;
		break;
	case 0xd3:
		lh5801_drr(0, X);
		m_icount -= 12;
		break;
	case 0xd5:
		lh5801_shr();
		m_icount -= 6;
		break;
	case 0xd7:
		lh5801_drl(0, X);
		m_icount -= 12;
		break;
	case 0xd9:
		lh5801_shl();
		m_icount -= 6;
		break;
	case 0xdb:
		lh5801_rol();
		m_icount -= 6;
		break;
	case 0xdd:
		lh5801_inc(&m_a);
		m_icount -= 5;
		break;
	case 0xdf:
		lh5801_dec(&m_a);
		m_icount -= 5;
		break;
	case 0xe1:
		m_pu = 1; /*spu*/
		m_icount -= 4;
		break;
	case 0xe3:
		m_pu = 0; /*rpu*/
		m_icount -= 4;
		break;
	case 0xe9:
		adr = lh5801_readop_word();
		lh5801_and_mem(0, adr, trd(0, P++));
		m_icount -= 19;
		break;
	case 0xeb:
		adr = lh5801_readop_word();
		lh5801_ora_mem(0, adr, trd(0, P++));
		m_icount -= 19;
		break;
	case 0xed:
		adr = lh5801_readop_word();
		lh5801_bit(trd(0, adr), trd(0, P++));
		m_icount -= 16;
		break;
	case 0xef:
		adr = lh5801_readop_word();
		lh5801_add_mem(0, adr, trd(0, P++));
		m_icount -= 19;
		break;
	case 0xf1:
		lh5801_aex();
		m_icount -= 6;
		break;
	case 0xf5: /*tin*/
		twr(0, Y++, trd(0, X++));
		m_icount -= 7;
		break;
	case 0xf7: /*cin*/
		lh5801_cpa(m_a, trd(0, X++));
		m_icount -= 7;
		break;
	case 0xf9:
		m_t &= ~C;
		m_icount -= 4;
		break;
	case 0xfb:
		m_t |= C;
		m_icount -= 4;
		break;
	case 0xfd:
		lh5801_instruction_fd();
		break;
	case 0xc0: case 0xc2: case 0xc4: case 0xc6:
	case 0xc8: case 0xca: case 0xcc: case 0xce:
	case 0xd0: case 0xd2: case 0xd4: case 0xd6:
	case 0xd8: case 0xda: case 0xdc: case 0xde:
	case 0xe0: case 0xe2: case 0xe4: case 0xe6:
	case 0xe8: case 0xea: case 0xec: case 0xee:
	case 0xf0: case 0xf2: case 0xf4: case 0xf6:
	case 0xf8: case 0xfa: case 0xfc: case 0xfe:
		lh5801_vector(1, oper);
		m_icount -= 4;
		break;
	default:
		logerror("lh5801 illegal opcode at %.4x %.2x\n",P-1, oper);
	}

}
